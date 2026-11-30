#include "filtros.h"
#include <math.h>

float filtrarSensor(float atual, float anterior, float polo) {
    return polo * anterior + (1 - polo) * atual;
}

float filtrarVelocidade(float atual, float anterior, float polo) {
    return polo * anterior + (1.0f - polo) * atual;
}

float calcularPoloVelocidade(float periodoMs) {
    return powf(0.4f, periodoMs / 5.0f);
}
