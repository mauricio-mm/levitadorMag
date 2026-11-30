#include "identificacao.h"
#include <math.h>
#include <stddef.h>

// Sequencias originais A/B; tempos em ms, niveis relativos ao setpoint.
struct Degrau { int8_t nivel; uint16_t ms; };
static constexpr Degrau seqA[] = {
    {1,2000},{-1,1500},{1,250},{-1,400},{1,650},{0,1000},
    {-1,2000},{1,150},{-1,300},{1,1000},{-1,650},{1,1500},
    {0,700},{1,400},{-1,150},{1,300},{-1,1000},{1,2000},
    {-1,250},{0,500},{-1,1500},{1,650},{-1,400},{1,1000}
};
static constexpr Degrau seqB[] = {
    {-1,1500},{1,1000},{-1,300},{1,650},{-1,150},{0,700},
    {1,2000},{-1,400},{1,250},{-1,1000},{1,1500},{-1,650},
    {0,1000},{-1,2000},{1,300},{-1,250},{1,400},{-1,150},
    {1,1000},{0,500},{1,1500},{-1,650},{1,2000},{-1,400}
};
static constexpr uint32_t BASELINE_US = 5000000UL, RECUPERACAO_US = 5000000UL;
static constexpr uint32_t LIMITE_FORA_US = 100000UL;

static const Degrau *sequencia(int modo) {return (modo == 1 || modo == 3 || modo == 5) ? seqA : seqB;}

static float amplitude(int modo) {
    if (modo == 5 || modo == 6) return 0.025f;
    if (modo == 3 || modo == 4) return 0.10f;
    return 0.05f;
}

static constexpr int TOTAL = sizeof(seqA)/sizeof(seqA[0]);
static_assert(sizeof(seqA)/sizeof(seqA[0]) == sizeof(seqB)/sizeof(seqB[0]), "Sequencias diferentes");

bool Identificacao::selecionar(int modo) {
    if (pendente || modo < 0 || modo > 6) return false;
    modoAtual = modo; return true;
}

void Identificacao::evento(char tipo, char motivo, uint32_t agora, uint32_t duracao, float referencia, EmitirIdentificacao emitir) const {
    emitir({tipo, motivo, etapa, modoAtual, referencia, agora, duracao});
}

bool Identificacao::iniciar(uint32_t agora, float referencia, EmitirIdentificacao emitir) {
    if (pendente || !modoAtual || !isfinite(referencia) || referencia < 1.45f || referencia > 1.65f) return false;
    pendente = true; etapa = -1; inicio = inicioEtapa = agora;
    refBase = referencia; fora = false; foraDesde = 0; nBase = 0; mediaBase = m2Base = 0;
    evento('I', 0, agora, BASELINE_US, refBase, emitir);
    return true;
}

void Identificacao::cancelar(char motivo, uint32_t agora, float &referencia, EmitirIdentificacao emitir) {
    if (!pendente) return;
    referencia = refBase; pendente = false;
    evento(motivo == 'F' ? 'F' : 'X', motivo, agora, agora-inicio, referencia, emitir);
    etapa = -1; fora = false;
}

void Identificacao::atualizar(uint32_t agora, uint32_t dt, float altura, float pwm, float pwmMin, float pwmMax, float &referencia, EmitirIdentificacao emitir) {
    if (!pendente) return;
    if (dt > 5000UL) { cancelar('t', agora, referencia, emitir); return; }
    if (!isfinite(altura) || !isfinite(pwm)) { cancelar('f', agora, referencia, emitir); return; }
    bool foraAgora = altura < refBase-0.40f || altura > refBase+0.55f || pwm <= pwmMin || pwm >= pwmMax;
    if (foraAgora) {
        if (!fora) { fora = true; foraDesde = agora; }
        else if (agora-foraDesde >= LIMITE_FORA_US) { cancelar('a', agora, referencia, emitir); return; }
    } else fora = false;
    if (etapa < 0) {
        ++nBase;
        float delta = altura-mediaBase;
        mediaBase += delta/nBase; m2Base += delta*(altura-mediaBase);
        if (agora-inicioEtapa < BASELINE_US) return;
        float dp = nBase > 1 ? sqrtf(fmaxf(0.0f,m2Base/(nBase-1))) : INFINITY;
        if (fabsf(mediaBase-refBase)>0.25f || dp>0.15f) { cancelar('e', agora, referencia, emitir); return; }
        etapa = 0;
    } else if (etapa == TOTAL) {
        if (agora-inicioEtapa >= RECUPERACAO_US) cancelar('F', agora, referencia, emitir);
        return;
    } else {
        if (agora-inicioEtapa < (uint32_t)sequencia(modoAtual)[etapa].ms*1000UL) return;
        ++etapa;
    }
    inicioEtapa = agora;
    if (etapa == TOTAL) {
        referencia = refBase;
        evento('R', 0, agora, RECUPERACAO_US, referencia, emitir);
    } else {
        const Degrau &d = sequencia(modoAtual)[etapa];
        referencia = refBase + amplitude(modoAtual) * d.nivel;
        evento('D', 0, agora, (uint32_t)d.ms*1000UL, referencia, emitir);
    }
}
