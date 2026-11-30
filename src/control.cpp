#include <Arduino.h>
#include "esp32-hal-cpu.h"
#include "control.h"
#include "altura.h"
#include "lqg.h"
#include "integrador.h"
#include "derivador.h"
#include "compensador.h"
#include "filtros.h"
#include "identificacao.h"
#include <math.h>
#include <freertos/task.h>

#define SENSOR1_PIN 32
#define MOTOR_IN1 22
#define MOTOR_IN2 23
#define ENA 25

float ALTURA_REFERENCIA = 1.55f;
float PWM_BASE = 168.4f;
float KP = 31.0f;
float KD = 1.2f;
static float polo = 0.7f;
static float poloVelocidade = 0.69314f;
static float beta = 0.367f;
static float KI = 3.0f; // k=0 preserva o PD original

static IntegralLenta integral;
static Derivador derivador;

const int PWM_MIN = 0;
const int PWM_MAX = 240;
const uint32_t INTERVALO_CONTROLE = 1000;
static uint32_t INTERVALO_VELOCIDADE = 2000;
const uint32_t INTERVALO_PRINT = 10000;

// Estado do controle: acessado exclusivamente pelo loop Arduino (apos setup).
static bool controleAtivo = false;
static Identificacao identificacao;
static float referenciaOriginal = 0;
static float alturaFiltrada = 0, alturaFiltradaAnterior = 0;
static float pwmCalculado = 0;
static uint32_t ultimoControle = 0;
static uint32_t ultimoPrint = 0, inicioEnsaio = 0;

// m0: PD original. m1: PD + observador em sombra. Nenhum caminho LQG->PWM.
static int modoLqg = 0;
static bool lqgPronto = false;
static uint32_t nEq = 0;
static float mediaH = 0, m2H = 0, mediaPWM = 0;
static LqgLeitura leituraLqg = {};
static void reiniciarSombra() {
    lqgPronto = false; nEq = 0; mediaH = m2H = mediaPWM = 0;
    leituraLqg = {NAN,NAN,NAN,NAN,false};
}
static Resumo resumo = {};
QueueHandle_t filaComandos = NULL, filaParada = NULL;
QueueHandle_t filaLogs = NULL, filaEventos = NULL;

static void acumular(Estatistica &e, uint32_t dt) {
    if (e.n == 0 || dt < e.minimo) e.minimo = dt;
    if (dt > e.maximo) e.maximo = dt;
    e.n++;
    e.soma += dt;
}

// Nenhuma operacao de Serial no ciclo de controle.
static void emitirEvento(char tipo, float a = 0, float b = 0, float c = 0) {
    Evento evento = {};
    evento.tipo = tipo;
    evento.a = a;
    evento.b = b;
    evento.c = c;
    if (tipo == 'p' || tipo == 'f' || tipo == 'l') evento.resumo = resumo;
    if (xQueueSend(filaEventos, &evento, 0) != pdPASS && (tipo == 'C' || tipo == 'U' || tipo == 'N')) resumo.eventosIdentPerdidos++;
}

// Encaminha eventos do modulo para a tarefa Serial, com o relogio do CSV.
static void emitirIdent(const EventoIdentificacao &e) {
    Evento evento = {};
    evento.tipo = e.tipo; evento.motivo = e.motivo;
    evento.a = e.referencia; evento.b = e.etapa; evento.c = e.modo;
    evento.tempo = e.tempo; evento.tempoEnsaio = e.tempo - inicioEnsaio;
    evento.duracaoIdent = e.duracao;
    if (xQueueSend(filaEventos, &evento, 0) != pdPASS) resumo.eventosIdentPerdidos++;
}

static void iniciarIdent() {
    // Use h com controle pausado, para definir um novo ponto de equilibrio.
    if (!controleAtivo || modoLqg || identificacao.ativa() || !identificacao.modo() ||
        fabsf(ALTURA_REFERENCIA-referenciaOriginal)>0.0001f ||
        ALTURA_REFERENCIA<1.45f || ALTURA_REFERENCIA>1.65f) { emitirEvento('G'); return; }
    emitirEvento('C', KP, KD, polo);
    emitirEvento('U', PWM_BASE, beta, poloVelocidade);
    emitirEvento('N', KI, integral.valor, INTERVALO_VELOCIDADE/1000.0f);
    identificacao.iniciar(micros(), ALTURA_REFERENCIA, emitirIdent);
}

static void desligarMotor() {
    analogWrite(ENA, 0);
    pwmCalculado = 0;
}

static void pararControle(char motivo) {
    desligarMotor();
    integral.reset();
    identificacao.cancelar(motivo, micros(), ALTURA_REFERENCIA, emitirIdent);
    if (!controleAtivo) return;
    controleAtivo = false;
    emitirEvento(motivo);
}

static void iniciarControle() {
    if (controleAtivo) return;
    resumo = {};
    integral.reset();
    reiniciarSombra();
    int adcHall = analogRead(SENSOR1_PIN);
    float altura = calcularAlturaControle(adcHall);
    float alturaSeguranca = calcularAltura(adcHall);
    if (!isfinite(altura) || altura < 0.0f || !isfinite(alturaSeguranca) || alturaSeguranca < 0.0f) {
        desligarMotor();
        emitirEvento('f');
        return;
    }
    if (alturaSeguranca >= 3.00f) {
        desligarMotor();
        emitirEvento('l');
        return;
    }
    alturaFiltrada = alturaFiltradaAnterior = altura;
    ultimoControle = ultimoPrint = micros();
    derivador.reset(altura, ultimoControle);
    inicioEnsaio = ultimoControle;
    referenciaOriginal = ALTURA_REFERENCIA;
    controleAtivo = true;
    emitirEvento('s', beta, poloVelocidade, INTERVALO_VELOCIDADE / 1000.0f);
    emitirEvento('M', modoLqg, KI);
    emitirEvento('J', identificacao.modo());
}

static void aplicarComando(const Comando &cmd) {
    if (cmd.tipo == 's') iniciarControle();
    else if (cmd.tipo == 'g') iniciarIdent();
    else if (cmd.tipo == 'i') {
        if (!isfinite(cmd.a) || cmd.a < 0 || cmd.a > 6 || cmd.a != (int)cmd.a) return;
        if (identificacao.selecionar((int)cmd.a)) emitirEvento('J', identificacao.modo());
        else emitirEvento('b');
    }
    else if (cmd.tipo == 'm') {
        if (controleAtivo) { emitirEvento('q'); return; }
        if (cmd.a != 0 && cmd.a != 1) return;
        modoLqg = (int)cmd.a;
        reiniciarSombra();
        integral.reset();
        emitirEvento('M', modoLqg, KI);
    }
    else if (cmd.tipo == 'x') {
        if (identificacao.ativa()) identificacao.cancelar('x', micros(), ALTURA_REFERENCIA, emitirIdent);
        else emitirEvento('x');
    }
    else if (cmd.tipo == 'k') {
        if (controleAtivo) { emitirEvento('q'); return; }
        if (!isfinite(cmd.a) || cmd.a < 0.0f || cmd.a > 5.0f) return;
        KI = cmd.a;
        integral.reset();
        emitirEvento('K', KI);
    }
    else if (cmd.tipo == 'v' || cmd.tipo == 'b') {
        // Alterar a estrutura do controlador somente com PWM desligado.
        if (controleAtivo) { emitirEvento('q'); return; }
        if (cmd.tipo == 'v') {
            if (cmd.a != 1 && cmd.a != 2 && cmd.a != 3 && cmd.a != 5) return;
            INTERVALO_VELOCIDADE = (uint32_t)(cmd.a * 1000.0f);
            poloVelocidade = calcularPoloVelocidade(cmd.a);
            emitirEvento('V', cmd.a, poloVelocidade);
        } else {
            if (!isfinite(cmd.a) || cmd.a < 0.3f || cmd.a > 1.0f) return;
            beta = cmd.a;
            emitirEvento('B', beta);
        }
    }
    else if (identificacao.ativa()) emitirEvento('b');
    else if (modoLqg && controleAtivo && (cmd.tipo == 'c' || cmd.tipo == 'h' || cmd.tipo == 'j')) emitirEvento('q');
    else if (cmd.tipo == 'c') {
        integral.reset();
        KP = cmd.a;
        KD = cmd.b;
        polo = cmd.c;
        emitirEvento('c', KP, KD, polo);
    }
    else if (cmd.tipo == 'h') {
        integral.reset();
        ALTURA_REFERENCIA = cmd.a;
        emitirEvento('h', ALTURA_REFERENCIA);
    }
    else if (cmd.tipo == 'j') {
        integral.reset();
        PWM_BASE = cmd.a;
        emitirEvento('j', PWM_BASE);
    }
}

// Controle no loop Arduino: mesma regra de tempo do firmware original.
// Somente a Serial roda em uma tarefa separada.
static void atualizarSombra(uint32_t agora, uint32_t dt, int pwmReal) {
    if (!modoLqg) return;
    uint32_t inicio = micros();
    if (dt > 1500) reiniciarSombra();
    else if (!lqgPronto) {
        // Aprende equilibrio local sob PD, antes ou depois da identificacao, nunca durante.
        if (agora-inicioEnsaio >= 3000000UL && !identificacao.ativa() && fabsf(ALTURA_REFERENCIA-referenciaOriginal)<0.0001f) {
            ++nEq;
            float delta = alturaFiltrada-mediaH;
            mediaH += delta/nEq;
            m2H += delta*(alturaFiltrada-mediaH);
            mediaPWM += (pwmReal-mediaPWM)/nEq;
            if (nEq >= 1000) {
                if (fabsf(mediaH-referenciaOriginal)<=0.30f && sqrtf(m2H/(nEq-1))<=0.15f && mediaPWM>=130 && mediaPWM<=210) {
                    lqgReset(mediaH,mediaPWM,referenciaOriginal);
                    lqgPronto = true;
                    emitirEvento('E',mediaH,mediaPWM,referenciaOriginal);
                } else reiniciarSombra();
            }
        } else reiniciarSombra();
    }
    if (lqgPronto) {
        leituraLqg = lqgPasso(alturaFiltrada,ALTURA_REFERENCIA,pwmReal);
        if (!leituraLqg.valido) reiniciarSombra();
    }
    acumular(resumo.observador,micros()-inicio);
}

static void preencherSombra(Log &log) {
    log.modo = modoLqg;
    log.lqgValido = lqgPronto && leituraLqg.valido;
    log.pwmLqg = leituraLqg.pwm;
    log.alturaLqg = leituraLqg.altura;
    log.perturbacaoLqg = leituraLqg.perturbacao;
    log.inovacaoLqg = leituraLqg.inovacao;
}

void executarControle() {
    if (controleAtivo && (uint32_t)(micros() - ultimoControle) < INTERVALO_CONTROLE) return;
    uint8_t parar;
    if (xQueueReceive(filaParada, &parar, 0) == pdPASS) {
        xQueueReset(filaComandos);
        pararControle('p');
        return;
    }
    Comando cmd;
    if (xQueueReceive(filaComandos, &cmd, 0) == pdPASS) {
        bool estavaAtivo = controleAtivo;
        aplicarComando(cmd);
        if (!estavaAtivo && controleAtivo) return;
    }
    if (!controleAtivo) {
        vTaskDelay(1);
        return;
    }

    uint32_t agora = micros();
    uint32_t dtControle = agora - ultimoControle;
    ultimoControle = agora;
    acumular(resumo.controle, dtControle);

    int adcHall = analogRead(SENSOR1_PIN);
    float alturaAtual = calcularAlturaControle(adcHall);
    float alturaSeguranca = calcularAltura(adcHall);
    if (!isfinite(alturaAtual) || alturaAtual < 0.0f || !isfinite(alturaSeguranca) || alturaSeguranca < 0.0f) {
        pararControle('f');
        return;
    }

    alturaFiltrada = filtrarSensor(alturaAtual, alturaFiltradaAnterior, polo);
    uint32_t dtDerivativo = derivador.atualizar(alturaFiltrada, agora, INTERVALO_VELOCIDADE, poloVelocidade);
    if (dtDerivativo) acumular(resumo.derivativo, dtDerivativo);
    float velocidade = derivador.velocidade;
    alturaFiltradaAnterior = alturaFiltrada;

    // Protecao independente da escala do PD; exige novo comando s.
    if (alturaSeguranca >= 3.00f) {
        desligarMotor();
        Log log = {agora, alturaFiltrada, ALTURA_REFERENCIA, ALTURA_REFERENCIA - alturaFiltrada, velocidade, PWM_BASE, KP, KD, 0, adcHall};
        reiniciarSombra();
        integral.reset();
        preencherSombra(log);
        log.integralHabilitada = KI > 0.0f && modoLqg == 0;
        if (xQueueSend(filaLogs, &log, 0) != pdPASS) resumo.logsPerdidos++;
        xQueueReset(filaComandos);
        pararControle('l');
        return;
    }

    identificacao.atualizar(agora, dtControle, alturaFiltrada, pwmCalculado, PWM_MIN, PWM_MAX, ALTURA_REFERENCIA, emitirIdent);

    // PD 2DOF em torno da referencia inicial: beta atua apenas na variacao de r.
    // Com beta=1, a lei original e preservada, inclusive a partida.
    float referenciaEfetiva = calcularReferenciaEfetiva(ALTURA_REFERENCIA, referenciaOriginal, beta);
    float erro = ALTURA_REFERENCIA - alturaFiltrada; // erro de rastreamento para log
    float erroControle = referenciaEfetiva - alturaFiltrada;
    float P = KP * erroControle;
    float D = derivador.calcular(KD);
    float compensacao = calcularCompensacaoPartida(erroControle, referenciaEfetiva, PWM_BASE, KP, PWM_MAX);
    float pwmPD = PWM_BASE + P + D + compensacao;
    // Caminho original intacto quando KI=0 ou LQG em sombra.
    if (KI > 0.0f && modoLqg == 0)
        pwmPD += integral.passo(erro, KI, pwmPD, dtControle, true, false, PWM_MIN, PWM_MAX);
    pwmCalculado = constrain(pwmPD, (float)PWM_MIN, (float)PWM_MAX);

    int pwmAplicado = (int)pwmCalculado;
    analogWrite(ENA, pwmAplicado);
    if (modoLqg) atualizarSombra(agora, dtControle, pwmAplicado);

    if (agora - ultimoPrint >= INTERVALO_PRINT) {
        ultimoPrint = agora;
        Log log = {agora, alturaFiltrada, ALTURA_REFERENCIA, erro, velocidade, PWM_BASE, KP, KD, pwmAplicado, adcHall};
        preencherSombra(log);
        log.integralHabilitada = KI > 0.0f && modoLqg == 0;
        log.pwmI = integral.valor;
        log.integralAtiva = integral.ativo;
        if (xQueueSend(filaLogs, &log, 0) != pdPASS) resumo.logsPerdidos++;
    }
}

bool configurarControle() {
    setCpuFrequencyMhz(240);
    analogReadResolution(12);
    analogSetPinAttenuation(SENSOR1_PIN, ADC_11db);
    pinMode(SENSOR1_PIN, INPUT);
    pinMode(MOTOR_IN1, OUTPUT);
    pinMode(MOTOR_IN2, OUTPUT);
    pinMode(ENA, OUTPUT);
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
    desligarMotor();

    filaComandos = xQueueCreate(8, sizeof(Comando));
    filaParada = xQueueCreate(1, sizeof(uint8_t));
    filaLogs = xQueueCreate(32, sizeof(Log));
    filaEventos = xQueueCreate(8, sizeof(Evento));
    return filaComandos && filaParada && filaLogs && filaEventos;
}
