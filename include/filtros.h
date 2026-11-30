#pragma once

float filtrarSensor(float atual, float anterior, float polo);
float filtrarVelocidade(float atual, float anterior, float polo);
float calcularPoloVelocidade(float periodoMs);
