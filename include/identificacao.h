#pragma once
#include <stdint.h>

// Executado exclusivamente no loop de controle. Sem Serial, delay ou alocacao.
struct EventoIdentificacao {
    char tipo, motivo;
    int etapa, modo;
    float referencia;
    uint32_t tempo, duracao;
};
using EmitirIdentificacao = void (*)(const EventoIdentificacao &);

class Identificacao {
public:
    bool ativa() const { return pendente; }
    int modo() const { return modoAtual; }
    bool selecionar(int modo);
    bool iniciar(uint32_t agora, float referencia, EmitirIdentificacao emitir);
    void atualizar(uint32_t agora, uint32_t dt, float altura, float pwm, float pwmMin, float pwmMax, float &referencia, EmitirIdentificacao emitir);
    void cancelar(char motivo, uint32_t agora, float &referencia, EmitirIdentificacao emitir);
private:
    int modoAtual = 1, etapa = -1; // A, +/-0.5 mm, pronta para g
    bool pendente = false, fora = false;
    uint32_t inicio = 0, inicioEtapa = 0, foraDesde = 0, nBase = 0;
    float refBase = 0, mediaBase = 0, m2Base = 0;
    void evento(char tipo, char motivo, uint32_t agora, uint32_t duracao, float referencia, EmitirIdentificacao emitir) const;
};
