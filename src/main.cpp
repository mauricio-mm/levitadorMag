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
    Serial.printf("Pulso automatico: %s | Ref: %.2f cm | Base: %.0f | KP: %.2f | KD: %.2f\n",
        HABILITAR_PULSO ? "ATIVO" : "DESABILITADO", ALTURA_REFERENCIA, PWM_BASE, KP, KD);
    if (!iniciarTarefaSerial()) falhaInicializacao("Falha ao criar tarefa serial");
}

void loop() {
    executarControle();
}
