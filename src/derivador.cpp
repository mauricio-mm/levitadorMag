#include "derivador.h"
#include "filtros.h"

void Derivador::reset(float altura, uint32_t agora) {
    alturaAnterior = altura;
    velocidade = velocidadeBruta = 0.0f;
    ultimoCalculo = agora;
}

uint32_t Derivador::atualizar(float altura, uint32_t agora, uint32_t intervalo, float polo) {
    if (agora - ultimoCalculo < intervalo) return 0;
    uint32_t dtUs = agora - ultimoCalculo;
    float dtVelocidade = dtUs / 1000000.0f;
    velocidadeBruta = (altura - alturaAnterior) / dtVelocidade;
    velocidade = filtrarVelocidade(velocidadeBruta, velocidade, polo);
    alturaAnterior = altura;
    ultimoCalculo = agora;
    return dtUs;
}

float Derivador::calcular(float kd) const { return -kd * velocidade; }
