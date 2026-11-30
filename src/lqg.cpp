#include "lqg.h"
#include <cmath>

// Matrizes exportadas do MATLAB, mesma realizacao modal e ordem dos estados.
static constexpr float A[7][7] = {
    {0.805423418414656f,0,0,0,0,0,0},
    {0,1.04405538456645f,0,0,0,0,0},
    {0,0,0.988845667777039f,0.0128633464232114f,0,0,0},
    {0,0,-0.0128633464232114f,0.988845667777039f,0,0,0},
    {0,0,0,0,0.999206392823915f,0,0},
    {0,0,0,0,0,0.995724624947844f,0.0889817184639563f},
    {0,0,0,0,0,-0.0889817184639562f,0.888946562791096f}
};
static constexpr float B[7] = {0.00194132173953459f,-0.000767163987968387f,-0.000676994697186809f,0.000817663369763111f,-0.000102242797395966f,0,0};
static constexpr float C[7] = {-0.00931943206004564f,-0.796268328128406f,0.200638612019171f,-0.526684070160969f,0.0909149341600191f,1,0};
static constexpr float K[5] = {-0.125382165363706f,-319.049270457132f,47.7628040813036f,-68.5659144747354f,16.4971248456316f};
static constexpr float L[7] = {0.00103457301208957f,-1.63965221178715f,-0.000730955869772223f,0.00560050216389485f,-0.00103416253415811f,-0.596530000341725f,1.29985241433122f};
static constexpr float Nr = 185.867406539497f;
static float x[7] = {}, h0 = 0, u0 = 0, r0 = 0;

void lqgReset(float alturaEquilibrio, float pwmEquilibrio, float referenciaEquilibrio) {
    for (float &xi : x) xi = 0;
    h0 = alturaEquilibrio; u0 = pwmEquilibrio; r0 = referenciaEquilibrio;
}

LqgLeitura lqgPasso(float alturaHall, float referencia, int pwmAplicado) {
    // Preditor: saida e comando hipotetico calculados com xhat[k].
    float h = 0, pwm = u0 + Nr*(referencia-r0);
    for (int i=0; i<5; ++i) { h += C[i]*x[i]; pwm -= K[i]*x[i]; }
    float inovacao = alturaHall-h0-h-x[5];
    LqgLeitura out = {pwm,h0+h,x[5],inovacao,true};
    float xn[7], u = pwmAplicado-u0;
    if (!std::isfinite(pwm) || !std::isfinite(out.altura) || !std::isfinite(inovacao)) return {NAN,NAN,NAN,NAN,false};
    for (int i=0; i<7; ++i) {
        xn[i] = B[i]*u + L[i]*inovacao;
        for (int j=0; j<7; ++j) xn[i] += A[i][j]*x[j];
        if (!std::isfinite(xn[i]) || std::fabs(xn[i])>100.0f) return {NAN,NAN,NAN,NAN,false};
    }
    for (int i=0; i<7; ++i) x[i] = xn[i];
    return out;
}
