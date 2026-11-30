#pragma once
#include <stdint.h>

struct Derivador {
    float velocidade = 0.0f, velocidadeBruta = 0.0f, alturaAnterior = 0.0f;
    uint32_t ultimoCalculo = 0;

    void reset(float altura, uint32_t agora);
    // Retorna o intervalo efetivo (us), ou zero se ainda nao for hora de atualizar.
    uint32_t atualizar(float altura, uint32_t agora, uint32_t intervalo, float polo);
    float calcular(float kd) const;
};
