#pragma once

struct LqgLeitura {
    float pwm, altura, perturbacao, inovacao;
    bool valido;
};

// Observador aumentado: unidades cm e PWM, Ts nominal 1 ms.
void lqgReset(float alturaEquilibrio, float pwmEquilibrio, float referenciaEquilibrio);
LqgLeitura lqgPasso(float alturaHall, float referencia, int pwmAplicado);
