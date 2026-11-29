#include "altura.h"

const int TOTAL_PONTOS = 19;

const float adcCalibrado[TOTAL_PONTOS] = {
    1013.615f,
    1227.000f,
    1364.000f,
    1606.000f,
    1808.000f,
    1991.000f,
    2189.000f,
    2347.000f,
    2471.000f,
    2539.000f,
    2608.500f,
    2651.000f,
    2706.500f,
    2741.000f,
    2787.000f,
    2829.000f,
    2854.500f,
    2879.000f,
    2906.902f
};

const float alturaCalibrada[TOTAL_PONTOS] = {
    0.000f,
    0.443f,
    0.800f,
    0.921f,
    1.022f,
    1.113f,
    1.212f,
    1.291f,
    1.353f,
    1.543f,
    1.793f,
    1.995f,
    2.022f,
    2.243f,
    2.543f,
    2.743f,
    3.243f,
    3.743f,
    4.197f
};

float calcularAltura(float adc) {
    if (adc <= adcCalibrado[0]) {
        return alturaCalibrada[0];
    }

    if (adc >= adcCalibrado[TOTAL_PONTOS - 1]) {
        return alturaCalibrada[TOTAL_PONTOS - 1];
    }

    for (int i = 0; i < TOTAL_PONTOS - 1; i++) {
        if (adc >= adcCalibrado[i] && adc <= adcCalibrado[i + 1]) {
            float proporcao = (adc - adcCalibrado[i]) / (adcCalibrado[i + 1] - adcCalibrado[i]);

            return alturaCalibrada[i] + proporcao * (alturaCalibrada[i + 1] - alturaCalibrada[i]);
        }
    }

    return -1.0f;
}

// Linearizacao local na escala da calibracao original.
static const float ADC_EQ = 2541.22f;
static const float ALTURA_EQ = 1.55f;
static const float GANHO_HALL = 0.003167f;

static float alturaLinear(float adc) {
    return ALTURA_EQ + GANHO_HALL * (adc - ADC_EQ);
}

// Transicao cubica de Hermite: continuidade de altura e inclinacao.
static float transicao(float adc, float a, float b, float ya, float yb, float ma, float mb) {
    float t = (adc - a) / (b - a);
    float t2 = t * t, t3 = t2 * t;
    return (2 * t3 - 3 * t2 + 1) * ya + (t3 - 2 * t2 + t) * (b - a) * ma
        + (-2 * t3 + 3 * t2) * yb + (t3 - t2) * (b - a) * mb;
}

float calcularAlturaControle(float adc) {
    if (adc <= 2450.0f || adc >= 2650.0f) return calcularAltura(adc);
    if (adc < 2500.0f) {
        const float m = (alturaCalibrada[8] - alturaCalibrada[7]) / (adcCalibrado[8] - adcCalibrado[7]);
        return transicao(adc, 2450.0f, 2500.0f, calcularAltura(2450.0f), alturaLinear(2500.0f), m, GANHO_HALL);
    }
    if (adc <= 2600.0f) return alturaLinear(adc);
    const float m = (alturaCalibrada[11] - alturaCalibrada[10]) / (adcCalibrado[11] - adcCalibrado[10]);
    return transicao(adc, 2600.0f, 2650.0f, alturaLinear(2600.0f), calcularAltura(2650.0f), GANHO_HALL, m);
}
