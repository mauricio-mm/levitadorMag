#pragma once
#include <stdint.h>

// I em unidades de PWM; KI em PWM/(cm*s).
struct IntegralLenta {
    float valor = 0.0f;
    bool ativo = false;
    uint32_t permanencia = 0;

    void reset();
    float passo(float erro, float ki, float pwmPD, uint32_t dtUs, bool habilitado, bool congelar, float pwmMin, float pwmMax);
};
