#include <Arduino.h>
#include "compensador.h"

// PD 2DOF em torno da referencia inicial: beta atua apenas na variacao de r.
float calcularReferenciaEfetiva(float referencia, float referenciaOriginal, float beta) {
    return beta == 1.0f ? referencia : referenciaOriginal + beta * (referencia - referenciaOriginal);
}

float calcularCompensacaoPartida(float erroControle, float referenciaEfetiva, float pwmBase, float kp, int pwmMax) {
    float fatorPartida = constrain(erroControle / referenciaEfetiva, 0.0f, 1.0f);
    float ganhoPartida = max(0.0f, pwmMax - (pwmBase + kp * referenciaEfetiva));
    return ganhoPartida * fatorPartida * fatorPartida;
}
