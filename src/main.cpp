#include <Arduino.h>
#include <freertos/task.h>
#include "control.h"
#include "serial_io.h"
#include "comandos.h"

static void falhaInicializacao(const char *msg) {
    // Nenhum comando de inicio e processado se a inicializacao falhar.
    Serial.println(msg);
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

void setup() {
    Serial.begin(115200);
    if (!configurarControle()) falhaInicializacao("Falha ao criar filas");
    Serial.println("Tempo_us,ADC,Altura_cm,Ref_cm,Vel_cm_s,PWM");
    Serial.print("Levitador Hall pronto (controle no loop, Serial em tarefa). ");
    imprimirAjudaComandos();
    Serial.printf("Identificacao manual (g; padrao i1) | Ref: %.2f cm | Base: %.2f | KP: %.2f | KD: %.2f\n",
        ALTURA_REFERENCIA, PWM_BASE, KP, KD);
    if (!iniciarTarefaSerial()) falhaInicializacao("Falha ao criar tarefa serial");

    // Inicia uma unica vez ao energizar, usando o mesmo fluxo do comando s.
    const Comando iniciar = {'s', 0.0f, 0.0f, 0.0f};
    if (xQueueSend(filaComandos, &iniciar, 0) != pdPASS)
        falhaInicializacao("Falha ao solicitar inicio automatico");
}

void loop() {
    executarControle();
}
