#include "integrador.h"
#include <math.h>

void IntegralLenta::reset() { valor = 0.0f; ativo = false; permanencia = 0; }

float IntegralLenta::passo(float erro, float ki, float pwmPD, uint32_t dtUs, bool habilitado, bool congelar, float pwmMin, float pwmMax) {
    if (!habilitado || ki <= 0.0f || !isfinite(erro) || !isfinite(pwmPD) || dtUs == 0 || dtUs > 5000) {
        reset(); return 0.0f;
    }
    const float dt = dtUs * 0.000001f;
    const float desvio = fabsf(erro);
    if (desvio >= 0.40f) { reset(); return 0.0f; }
    if (desvio > 0.30f) { ativo = false; permanencia = 0; }
    if (!ativo) {
        if (!congelar && desvio <= 0.20f) {
            permanencia += dtUs;
            if (permanencia >= 500000UL) ativo = true;
        } else permanencia = 0;
        if (!ativo) {
            // Retira a correcao lentamente ao sair da regiao de controle.
            const float descarga = 10.0f * dt;
            if (valor > descarga) valor -= descarga;
            else if (valor < -descarga) valor += descarga;
            else valor = 0.0f;
            return valor;
        }
    }
    if (congelar) return valor;
    float candidato = valor + ki * erro * dt;
    if (candidato > 5.0f) candidato = 5.0f;
    if (candidato < -5.0f) candidato = -5.0f;
    // Anti-windup: permite descarregar o integrador mesmo se saturado.
    if (!((candidato > valor && pwmPD + candidato > pwmMax) ||
          (candidato < valor && pwmPD + candidato < pwmMin))) valor = candidato;
    return valor;
}
