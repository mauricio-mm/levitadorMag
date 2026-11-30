#include <Arduino.h>
#include "comandos.h"
#include "control.h"
#include <math.h>
#include <stdio.h>

static void enviarComando(char tipo, float a = 0, float b = 0, float c = 0) {
    Comando cmd = {tipo, a, b, c};
    if (xQueueSend(filaComandos, &cmd, 0) != pdPASS) Serial.println("Fila de comandos cheia; tente novamente");
}

// Estado da leitura serial: exclusivo da tarefaSerial.
static char configuracao = 0;
static char entrada[64];
static size_t tamanhoEntrada = 0;
static bool entradaLonga = false;
static uint32_t ultimoByteSerial = 0;
const uint32_t TIMEOUT_SERIAL = 50;

static void processarCaractere(char ch) {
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
        if (ch != '\n' && ch != '\r' && ch != ';') {
            ultimoByteSerial = millis();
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
            if (configuracao == 'v') valido = a == 1 || a == 2 || a == 3 || a == 5;
            if (configuracao == 'i') valido = a >= 0 && a <= 6 && a == (int)a;
            if (configuracao == 'm') valido = a == 0 || a == 1;
            if (configuracao == 'k') valido = a >= 0.0f && a <= 5.0f;
            if (configuracao == 'b') valido = a >= 0.3f && a <= 1.0f;
        }
        if (valido) enviarComando(configuracao, a, b, c);
        else Serial.println("Valor ou formato invalido");
        configuracao = 0;
        tamanhoEntrada = 0;
        entradaLonga = false;
        return;
    }
    if (ch == 's') enviarComando('s');
    else if (ch == 'g') enviarComando('g');
    else if (ch == 'c' || ch == 'h' || ch == 'j' || ch == 'v' || ch == 'b' || ch == 'm' || ch == 'k' || ch == 'i') {
        configuracao = ch;
        tamanhoEntrada = 0;
        entradaLonga = false;
        if (ch == 'c') Serial.println("Digite KP,KD,Polo. Exemplo: 25,1,0.8");
        if (ch == 'h') Serial.println("Digite altura de referencia (1.0 a menos de 3.0 cm)");
        if (ch == 'j') Serial.println("Digite PWM base (0 a 230)");
        if (ch == 'v') Serial.println("Com controle pausado, digite periodo do derivativo em ms (1, 2, 3 ou 5)");
        if (ch == 'm') Serial.println("Com controle pausado: 0=PD, 1=PD + LQG sombra");
        if (ch == 'i') Serial.println("Com controle pausado: 0=normal, 1=A 0.5mm, 2=B 0.5mm, 3=A 1mm, 4=B 1mm, 5=A 0.25mm, 6=B 0.25mm");
        if (ch == 'k') Serial.println("Com controle pausado, digite KI (0 a 5; 0=PD original)");
        if (ch == 'b') Serial.println("Com controle pausado, digite beta (0.3 a 1.0; 1=original, 0.367=2DOF)");
    }
}

void processarComandosSerial() {
    for (int i = 0; i < 64 && Serial.available(); i++) processarCaractere((char)Serial.read());

    // O terminal pode enviar somente os caracteres, sem CR/LF.
    // Finaliza apos 50 ms de silencio, sem bloquear o controle.
    if (configuracao && (tamanhoEntrada || entradaLonga) && !Serial.available() &&
        (uint32_t)(millis() - ultimoByteSerial) >= TIMEOUT_SERIAL) processarCaractere('\n');
}

void imprimirAjudaComandos() {
    Serial.println("s=iniciar, p=parar, c=ganhos, h=altura, j=PWM, x=cancelar identificacao, v=periodo D, b=beta, m=modo (0/1), k=KI, i=ensaio (0..4), g=iniciar degraus");
}

bool imprimirRespostaComando(const Evento &evento) {
    switch (evento.tipo) {
        case 'c': Serial.printf("Novos ganhos: KP = %.2f | KD = %.2f | Polo = %.2f\n", evento.a, evento.b, evento.c); return true;
        case 'h': Serial.printf("Nova altura de referencia: %.2f cm\n", evento.a); return true;
        case 'j': Serial.printf("Novo PWM base: %.2f\n", evento.a); return true;
        case 'x': Serial.println("Nenhuma identificacao ativa para cancelar"); return true;
        case 'V': Serial.printf("Derivativo: periodo %.0f ms | Polo = %.5f\n", evento.a, evento.b); return true;
        case 'K': Serial.printf("KI = %.3f (0=PD original)\n", evento.a); return true;
        case 'B': Serial.printf("Beta = %.3f\n", evento.a); return true;
        case 'J': Serial.printf("[IDENT MODO] %.0f (0=normal, 1=A 0.5mm, 2=B 0.5mm, 3=A 1mm, 4=B 1mm, 5=A 0.25mm, 6=B 0.25mm)\n", evento.a); return true;
        case 'G': Serial.println("g recusado: requer m0 ativo, i1..i6, sem ensaio ativo e referencia inicial entre 1.45 e 1.65 cm"); return true;
        case 'q': Serial.println("Pause com p antes de alterar a configuracao"); return true;
        case 'b': Serial.println("Configuracao bloqueada durante identificacao"); return true;
        default: return false;
    }
}
