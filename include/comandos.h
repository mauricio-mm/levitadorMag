#pragma once

struct Evento;

// Chamadas somente pela tarefa Serial (ou no setup para a ajuda).
void processarComandosSerial();
void imprimirAjudaComandos();
bool imprimirRespostaComando(const Evento &evento);
