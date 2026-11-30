#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// Tipos compartilhados entre controle e comunicacao serial.
struct Estatistica {
    uint32_t n, minimo, maximo;
    uint64_t soma;
};
struct Resumo {
    Estatistica controle, derivativo, observador;
    uint32_t notificacoesPerdidas, logsPerdidos, eventosPulsoPerdidos;
};
struct Log {
    uint32_t tempo;
    float altura, ref, erro, vel, base, kp, kd;
    int pwm, adc;
    int modo, lqgValido;
    float pwmLqg, alturaLqg, perturbacaoLqg, inovacaoLqg;
    float pwmI;
    bool integralHabilitada, integralAtiva;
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

// As filas sao criadas antes de iniciar a tarefa Serial.
extern QueueHandle_t filaComandos, filaParada, filaLogs, filaEventos;

// Parametros do controle: ler no setup, antes de iniciar a tarefa Serial.
// Durante a execucao, alterar exclusivamente via filaComandos.
extern float ALTURA_REFERENCIA, PWM_BASE, KP, KD;
extern const bool HABILITAR_PULSO;

bool configurarControle();
void executarControle();
