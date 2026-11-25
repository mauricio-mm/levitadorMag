#ifndef ALTURA_H
#define ALTURA_H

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

#endif