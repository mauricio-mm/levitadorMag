#include <Arduino.h>
#include "esp32-hal-cpu.h"
#include "altura.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_timer.h>

#define SENSOR1_PIN 32
#define MOTOR_IN1 22
#define MOTOR_IN2 23
#define ENA 25

float ALTURA_REFERENCIA = 1.5f;
float PWM_BASE = 167.0f;
float KP = 25.0f;
float KD = 1.0f;
float polo = 0.8f;
float poloVelocidade = 0.4f;

const int PWM_MIN = 0;
const int PWM_MAX = 240;
const uint32_t INTERVALO_CONTROLE = 1000;
const uint32_t INTERVALO_VELOCIDADE = 5000;
const uint32_t INTERVALO_PRINT = 25000;

// Primeiro valide a levitacao sem pulso. Depois altere para true.
const bool HABILITAR_PULSO = false;
const uint32_t ESPERA_PULSO = 25000000UL;
const uint32_t DURACAO_PULSO = 1000000UL;
const float AMPLITUDE_PULSO = 0.05f;

// Estado do controle: acessado exclusivamente pela tarefaControle.
bool controleAtivo = false;
bool pulsoPendente = false, pulsoEmCurso = false;
float referenciaOriginal = 0;
float alturaFiltrada = 0, alturaFiltradaAnterior = 0;
float velocidade = 0, velocidadeBruta = 0, alturaAnteriorVelocidade = 0;
float pwmCalculado = 0;
uint32_t ultimoControle = 0, ultimoCalculoVelocidade = 0;
uint32_t ultimoPrint = 0, inicioEnsaio = 0, inicioPulso = 0;

struct Estatistica {
    uint32_t n, minimo, maximo;
    uint64_t soma;
};
struct Resumo {
    Estatistica controle, derivativo;
    uint32_t notificacoesPerdidas, logsPerdidos, eventosPulsoPerdidos;
};
struct Log {
    uint32_t tempo;
    float altura, ref, erro, vel, base, kp, kd;
    int pwm;
};
struct Comando {
    char tipo;
    float a, b, c;
};
struct Evento {
    char tipo;
    float a, b, c;
    Resumo resumo;
    uint32_t tempo, tempoEnsaio, duracaoPulso;
    char motivo;
};

Resumo resumo = {};
QueueHandle_t filaComandos = NULL, filaParada = NULL;
QueueHandle_t filaLogs = NULL, filaEventos = NULL;
TaskHandle_t handleControle = NULL;
esp_timer_handle_t timerControle = NULL;

void acumular(Estatistica &e, uint32_t dt) {
    if (e.n == 0 || dt < e.minimo) e.minimo = dt;
    if (dt > e.maximo) e.maximo = dt;
    e.n++;
    e.soma += dt;
}

// Nenhuma operacao de Serial na tarefa de controle.
void emitirEvento(char tipo, float a = 0, float b = 0, float c = 0) {
    Evento evento = {};
    evento.tipo = tipo;
    evento.a = a;
    evento.b = b;
    evento.c = c;
    if (tipo == 'p' || tipo == 'f') evento.resumo = resumo;
    xQueueSend(filaEventos, &evento, 0);
}

// Registra a transicao da referencia, sem escrever na Serial.
void emitirEventoPulso(char tipo, uint32_t agora, uint32_t duracao = 0, char motivo = 0) {
    Evento evento = {};
    evento.tipo = tipo;
    evento.a = ALTURA_REFERENCIA;
    evento.tempo = agora;
    evento.tempoEnsaio = agora - inicioEnsaio;
    evento.duracaoPulso = duracao;
    evento.motivo = motivo;
    if (xQueueSend(filaEventos, &evento, 0) != pdPASS) resumo.eventosPulsoPerdidos++;
}

void cancelarPulso(char motivo, uint32_t agora) {
    if (!pulsoPendente) return;
    bool iniciou = pulsoEmCurso;
    uint32_t duracao = iniciou ? agora - inicioPulso : 0;
    ALTURA_REFERENCIA = referenciaOriginal;
    pulsoPendente = false;
    pulsoEmCurso = false;
    emitirEventoPulso(motivo == 'F' && iniciou ? 'F' : 'X', agora, duracao, motivo == 'F' ? 't' : motivo);
}

void desligarMotor() {
    analogWrite(ENA, 0);
    pwmCalculado = 0;
}

void pararControle(char motivo) {
    desligarMotor();
    if (pulsoPendente) cancelarPulso(motivo, micros());
    if (!controleAtivo) return;
    controleAtivo = false;
    emitirEvento(motivo);
}

void iniciarControle() {
    if (controleAtivo) return;
    float altura = calcularAltura(analogRead(SENSOR1_PIN));
    if (!isfinite(altura) || altura < 0.0f) {
        desligarMotor();
        emitirEvento('f');
        return;
    }
    resumo = {};
    alturaFiltrada = alturaFiltradaAnterior = alturaAnteriorVelocidade = altura;
    velocidade = velocidadeBruta = 0.0f;
    ultimoControle = ultimoCalculoVelocidade = ultimoPrint = micros();
    inicioEnsaio = ultimoControle;
    referenciaOriginal = ALTURA_REFERENCIA;
    pulsoEmCurso = false;
    pulsoPendente = HABILITAR_PULSO && referenciaOriginal + AMPLITUDE_PULSO < 3.0f;
    controleAtivo = true;
    emitirEvento('s');
}

void aplicarComando(const Comando &cmd) {
    if (cmd.tipo == 's') iniciarControle();
    else if (cmd.tipo == 'x') {
        if (pulsoPendente) cancelarPulso('x', micros());
        else emitirEvento('x');
    }
    else if (pulsoPendente) emitirEvento('b');
    else if (cmd.tipo == 'c') {
        KP = cmd.a;
        KD = cmd.b;
        polo = cmd.c;
        emitirEvento('c', KP, KD, polo);
    }
    else if (cmd.tipo == 'h') {
        ALTURA_REFERENCIA = cmd.a;
        emitirEvento('h', ALTURA_REFERENCIA);
    }
    else if (cmd.tipo == 'j') {
        PWM_BASE = cmd.a;
        emitirEvento('j', PWM_BASE);
    }
}

void atualizarPulso(uint32_t agora) {
    if (!pulsoPendente) return;
    uint32_t tempo = agora - inicioEnsaio;
    if (tempo >= ESPERA_PULSO + DURACAO_PULSO) cancelarPulso('F', agora);
    else if (tempo >= ESPERA_PULSO) {
        ALTURA_REFERENCIA = referenciaOriginal + AMPLITUDE_PULSO;
        if (!pulsoEmCurso) {
            pulsoEmCurso = true;
            inicioPulso = agora;
            emitirEventoPulso('I', agora);
        }
    }
}

// Callback do esp_timer: apenas acorda a tarefa (contexto de tarefa, nao ISR).
void dispararControle(void *) {
    xTaskNotifyGive(handleControle);
}

void tarefaControle(void *) {
    for (;;) {
        uint32_t disparos = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint8_t parar;
        if (xQueueReceive(filaParada, &parar, 0) == pdPASS) {
            xQueueReset(filaComandos);
            pararControle('p');
            continue;
        }
        Comando cmd;
        if (xQueueReceive(filaComandos, &cmd, 0) == pdPASS) {
            bool estavaAtivo = controleAtivo;
            aplicarComando(cmd);
            if (!estavaAtivo && controleAtivo) continue;
        }
        if (!controleAtivo) continue;

        uint32_t agora = micros();
        uint32_t dtControle = agora - ultimoControle;
        if (disparos > 1) resumo.notificacoesPerdidas += disparos - 1;
        // Evita executar duas iteracoes quase juntas apos atraso do timer.
        if (dtControle < INTERVALO_CONTROLE / 2) {
            resumo.notificacoesPerdidas++;
            continue;
        }
        ultimoControle = agora;
        acumular(resumo.controle, dtControle);

        float alturaAtual = calcularAltura(analogRead(SENSOR1_PIN));
        if (!isfinite(alturaAtual) || alturaAtual < 0.0f) {
            pararControle('f');
            continue;
        }

        alturaFiltrada = polo * alturaFiltradaAnterior + (1 - polo) * alturaAtual;

        if (agora - ultimoCalculoVelocidade >= INTERVALO_VELOCIDADE) {
            uint32_t dtUs = agora - ultimoCalculoVelocidade;
            float dtVelocidade = dtUs / 1000000.0f;
            velocidadeBruta = (alturaFiltrada - alturaAnteriorVelocidade) / dtVelocidade;
            velocidade = poloVelocidade * velocidade + (1.0f - poloVelocidade) * velocidadeBruta;
            alturaAnteriorVelocidade = alturaFiltrada;
            ultimoCalculoVelocidade = agora;
            acumular(resumo.derivativo, dtUs);
        }
        alturaFiltradaAnterior = alturaFiltrada;

        atualizarPulso(agora);
        if (alturaFiltrada >= 3.00f) cancelarPulso('l', agora);

        // Mesma lei de controle da versao original.
        float erro = ALTURA_REFERENCIA - alturaFiltrada;
        float P = KP * erro;
        float D = -KD * velocidade;
        float fatorPartida = constrain(erro / ALTURA_REFERENCIA, 0.0f, 1.0f);
        float ganhoPartida = max(0.0f, PWM_MAX - (PWM_BASE + KP * ALTURA_REFERENCIA));
        float compensacao = ganhoPartida * fatorPartida * fatorPartida;
        float pwmPD = PWM_BASE + P + D + compensacao;
        pwmCalculado = constrain(pwmPD, (float)PWM_MIN, (float)PWM_MAX);
        if (alturaFiltrada >= 3.00f) pwmCalculado = 0.0f;

        int pwmAplicado = (int)pwmCalculado;
        analogWrite(ENA, pwmAplicado);

        if (agora - ultimoPrint >= INTERVALO_PRINT) {
            ultimoPrint = agora;
            Log log = {agora, alturaFiltrada, ALTURA_REFERENCIA, erro, velocidade, PWM_BASE, KP, KD, pwmAplicado};
            if (xQueueSend(filaLogs, &log, 0) != pdPASS) resumo.logsPerdidos++;
        }
    }
}

void imprimirEstatistica(const char *nome, const Estatistica &e) {
    if (!e.n) return;
    Serial.printf("%s: N=%lu | dt medio=%.3f us | min=%lu us | max=%lu us\n",
        nome, (unsigned long)e.n, (double)e.soma / e.n, (unsigned long)e.minimo, (unsigned long)e.maximo);
}

void imprimirEvento(const Evento &evento) {
    switch (evento.tipo) {
        case 's': Serial.println("Controle iniciado"); break;
        case 'p': case 'f':
            Serial.println(evento.tipo == 'p' ? "Controle pausado. PWM desligado" : "Falha na leitura. PWM desligado");
            imprimirEstatistica("Controle", evento.resumo.controle);
            imprimirEstatistica("Derivativo", evento.resumo.derivativo);
            Serial.printf("Disparos descartados: %lu | Logs descartados: %lu\n",
                (unsigned long)evento.resumo.notificacoesPerdidas, (unsigned long)evento.resumo.logsPerdidos);
            Serial.printf("Eventos de pulso descartados: %lu\n", (unsigned long)evento.resumo.eventosPulsoPerdidos);
            break;
        case 'I':
            Serial.printf("[PULSO INICIO] Tempo: %.6f s | Ensaio: %.6f s | Ref: %.2f cm\n",
                evento.tempo / 1000000.0, evento.tempoEnsaio / 1000000.0, evento.a);
            break;
        case 'F':
            Serial.printf("[PULSO FIM] Tempo: %.6f s | Ensaio: %.6f s | Ref: %.2f cm | Duracao: %.6f s\n",
                evento.tempo / 1000000.0, evento.tempoEnsaio / 1000000.0, evento.a, evento.duracaoPulso / 1000000.0);
            break;
        case 'X': {
            const char *motivo = evento.motivo == 'x' ? "comando x" : evento.motivo == 'p' ? "controle pausado" :
                evento.motivo == 'f' ? "falha de leitura" : evento.motivo == 'l' ? "limite superior" : "intervalo perdido";
            Serial.printf("[PULSO CANCELADO] Tempo: %.6f s | Ensaio: %.6f s | Ref: %.2f cm | Duracao: %.6f s | Motivo: %s\n",
                evento.tempo / 1000000.0, evento.tempoEnsaio / 1000000.0, evento.a, evento.duracaoPulso / 1000000.0, motivo);
            break;
        }
        case 'c': Serial.printf("Novos ganhos: KP = %.2f | KD = %.2f | Polo = %.2f\n", evento.a, evento.b, evento.c); break;
        case 'h': Serial.printf("Nova altura de referencia: %.2f cm\n", evento.a); break;
        case 'j': Serial.printf("Novo PWM base: %.2f\n", evento.a); break;
        case 'x': Serial.println("Nenhum pulso pendente para cancelar"); break;
        case 'b': Serial.println("Configuracao bloqueada durante ensaio de pulso"); break;
    }
}

void enviarComando(char tipo, float a = 0, float b = 0, float c = 0) {
    Comando cmd = {tipo, a, b, c};
    if (xQueueSend(filaComandos, &cmd, 0) != pdPASS) Serial.println("Fila de comandos cheia; tente novamente");
}

// Estado da leitura serial: exclusivo da tarefaSerial.
char configuracao = 0;
char entrada[64];
size_t tamanhoEntrada = 0;
bool entradaLonga = false;

void processarCaractere(char ch) {
    if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
    if (ch == 'p') {
        uint8_t parar = 1;
        xQueueOverwrite(filaParada, &parar);
        configuracao = 0;
        tamanhoEntrada = 0;
        entradaLonga = false;
        return;
    }
    if (ch == 'x') {
        configuracao = 0;
        tamanhoEntrada = 0;
        entradaLonga = false;
        enviarComando('x');
        return;
    }
    if (configuracao) {
        if (ch != '\n' && ch != '\r') {
            if (tamanhoEntrada < sizeof(entrada) - 1) entrada[tamanhoEntrada++] = ch;
            else entradaLonga = true;
            return;
        }
        if (!tamanhoEntrada && !entradaLonga) return;
        entrada[tamanhoEntrada] = '\0';
        float a = 0, b = 0, c = 0;
        char sobra;
        bool valido = false;
        if (!entradaLonga && configuracao == 'c') {
            valido = sscanf(entrada, "%f , %f , %f %c", &a, &b, &c, &sobra) == 3 &&
                isfinite(a) && isfinite(b) && isfinite(c) && a >= 0 && a <= 100 && b >= 0 && b <= 20 && c >= 0 && c < 1;
        } else if (!entradaLonga && sscanf(entrada, "%f %c", &a, &sobra) == 1 && isfinite(a)) {
            if (configuracao == 'h') valido = a >= 1.0f && a < 3.0f;
            if (configuracao == 'j') valido = a >= 0 && a <= 230;
        }
        if (valido) enviarComando(configuracao, a, b, c);
        else Serial.println("Valor ou formato invalido");
        configuracao = 0;
        tamanhoEntrada = 0;
        entradaLonga = false;
        return;
    }
    if (ch == 's') enviarComando('s');
    else if (ch == 'c' || ch == 'h' || ch == 'j') {
        configuracao = ch;
        tamanhoEntrada = 0;
        entradaLonga = false;
        if (ch == 'c') Serial.println("Digite KP,KD,Polo. Exemplo: 25,1,0.8");
        if (ch == 'h') Serial.println("Digite altura de referencia (1.0 a menos de 3.0 cm)");
        if (ch == 'j') Serial.println("Digite PWM base (0 a 230)");
    }
}

void tarefaSerial(void *) {
    for (;;) {
        for (int i = 0; i < 64 && Serial.available(); i++) processarCaractere((char)Serial.read());

        Evento evento;
        while (xQueueReceive(filaEventos, &evento, 0) == pdPASS) {
            // Ao parar, imprime os logs pendentes antes do resumo.
            if (evento.tipo == 'p' || evento.tipo == 'f') {
                Log log;
                for (int i = 0; i < 32 && xQueueReceive(filaLogs, &log, 0) == pdPASS; i++) {
                    Serial.printf("Tempo: %0.3f | Altura Filtrada: %.3f | Ref: %.2f | Erro: %.3f | Vel: %.3f | PWM: %d | Base: %.0f | KP: %.2f | KD: %.2f\n",
                        log.tempo / 1000000.0, log.altura, log.ref, log.erro, log.vel, log.pwm, log.base, log.kp, log.kd);
                }
            }
            imprimirEvento(evento);
        }
        Log log;
        if (xQueueReceive(filaLogs, &log, 0) == pdPASS) {
            Serial.printf("Tempo: %0.3f | Altura Filtrada: %.3f | Ref: %.2f | Erro: %.3f | Vel: %.3f | PWM: %d | Base: %.0f | KP: %.2f | KD: %.2f\n",
                log.tempo / 1000000.0, log.altura, log.ref, log.erro, log.vel, log.pwm, log.base, log.kp, log.kd);
        }
        vTaskDelay(1);
    }
}

void falhaInicializacao(const char *msg) {
    // Nenhum comando de inicio e processado se a inicializacao falhar.
    Serial.println(msg);
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

void setup() {
    Serial.begin(115200);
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
    if (!filaComandos || !filaParada || !filaLogs || !filaEventos) falhaInicializacao("Falha ao criar filas");

    if (xTaskCreatePinnedToCore(tarefaControle, "Controle", 4096, NULL, 5, &handleControle, 1) != pdPASS)
        falhaInicializacao("Falha ao criar tarefa de controle");

    esp_timer_create_args_t args = {};
    args.callback = dispararControle;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "PD_1ms";
    if (esp_timer_create(&args, &timerControle) != ESP_OK ||
        esp_timer_start_periodic(timerControle, INTERVALO_CONTROLE) != ESP_OK)
        falhaInicializacao("Falha ao iniciar timer de controle");

    Serial.println("Levitador FreeRTOS pronto. s=iniciar, p=parar, c=ganhos, h=altura, j=PWM, x=cancelar pulso");
    Serial.printf("Pulso automatico: %s | Ref: %.2f cm | Base: %.0f | KP: %.2f | KD: %.2f\n",
        HABILITAR_PULSO ? "ATIVO" : "DESABILITADO", ALTURA_REFERENCIA, PWM_BASE, KP, KD);

    if (xTaskCreatePinnedToCore(tarefaSerial, "Serial", 4096, NULL, 1, NULL, 0) != pdPASS)
        falhaInicializacao("Falha ao criar tarefa serial");
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}