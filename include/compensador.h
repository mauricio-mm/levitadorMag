#pragma once

float calcularReferenciaEfetiva(float referencia, float referenciaOriginal, float beta);
float calcularCompensacaoPartida(float erroControle, float referenciaEfetiva, float pwmBase, float kp, int pwmMax);
