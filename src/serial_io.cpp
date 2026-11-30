#include <Arduino.h>
#include "serial_io.h"
#include "control.h"
#include "comandos.h"
#include <freertos/task.h>

static void imprimirEstatistica(const char *nome, const Estatistica &e) {
    if (!e.n) return;
    Serial.printf("%s: N=%lu | dt medio=%.3f us | min=%lu us | max=%lu us\n",
        nome, (unsigned long)e.n, (double)e.soma / e.n, (unsigned long)e.minimo, (unsigned long)e.maximo);
}

static void imprimirEvento(const Evento &evento) {
    switch (evento.tipo) {
        case 's':
            Serial.println("Controle iniciado");
            Serial.printf("[CONFIG PD] Beta: %.3f | PoloVel: %.5f | Periodo D: %.0f ms\n", evento.a, evento.b, evento.c);
            break;
        case 'p': case 'f': case 'l':
            Serial.println(evento.tipo == 'p' ? "Controle pausado. PWM desligado" :
                evento.tipo == 'l' ? "Limite superior. PWM desligado; envie s para reiniciar" : "Falha na leitura. PWM desligado");
            imprimirEstatistica("Controle", evento.resumo.controle);
            imprimirEstatistica("Derivativo", evento.resumo.derivativo);
            imprimirEstatistica("Observador_execucao", evento.resumo.observador);
            Serial.printf("Disparos descartados: N/A (sem timer) | Logs descartados: %lu\n",
                (unsigned long)evento.resumo.logsPerdidos);
            Serial.printf("Eventos de pulso descartados: %lu\n", (unsigned long)evento.resumo.eventosPulsoPerdidos);
            break;
        case 'M':
            Serial.printf("[MODO] %.0f (0=PD, 1=PD + LQG sombra)\n",evento.a);
            if (evento.a == 1) Serial.println("Tempo_us,ADC,Altura_cm,Ref_cm,Vel_cm_s,PWM,PWM_LQG,Altura_LQG,Perturbacao_LQG,Inovacao_LQG,LQG_valido");
            else if (evento.b > 0.0f) {
                Serial.printf("[CONFIG I] KI: %.3f | Limite: +/-5 PWM\n", evento.b);
                Serial.println("Tempo_us,ADC,Altura_cm,Ref_cm,Vel_cm_s,PWM,PWM_I,I_ativo");
            } else Serial.println("Tempo_us,ADC,Altura_cm,Ref_cm,Vel_cm_s,PWM");
            break;
        case 'E':
            Serial.printf("[LQG EQUILIBRIO] Hall: %.5f cm | PWM: %.4f | Ref: %.4f cm\n",evento.a,evento.b,evento.c);
            break;
        case 'I':
            Serial.printf("[PULSO INICIO] Tempo: %.6f s | Ensaio: %.6f s | Ref: %.2f cm\n",
                evento.tempo / 1000000.0, evento.tempoEnsaio / 1000000.0, evento.a);
            break;
        case 'F':
            Serial.printf("[PULSO FIM] Tempo: %.6f s | Ensaio: %.6f s | Ref: %.2f cm | Duracao: %.6f s\n",
                evento.tempo / 1000000.0, evento.tempoEnsaio / 1000000.0, evento.a, evento.duracaoPulso / 1000000.0);
            break;
        case 'X': {
            const char *motivo = evento.motivo == 'x' ? "comando x" : evento.motivo == 'p' ? "controle pausado" :
                evento.motivo == 'f' ? "falha de leitura" : evento.motivo == 'l' ? "limite superior" : "intervalo perdido";
            Serial.printf("[PULSO CANCELADO] Tempo: %.6f s | Ensaio: %.6f s | Ref: %.2f cm | Duracao: %.6f s | Motivo: %s\n",
                evento.tempo / 1000000.0, evento.tempoEnsaio / 1000000.0, evento.a, evento.duracaoPulso / 1000000.0, motivo);
            break;
        }
        default: imprimirRespostaComando(evento); break;
    }
}

static void imprimirLogCSV(const Log &log) {
    if (log.modo == 1) {
        Serial.printf("%lu,%d,%.4f,%.4f,%.4f,%d,%.2f,%.4f,%.4f,%.4f,%d\n", (unsigned long)log.tempo,log.adc,log.altura,log.ref,log.vel,log.pwm,log.pwmLqg,log.alturaLqg,log.perturbacaoLqg,log.inovacaoLqg,log.lqgValido);
        return;
    }
    if (log.integralHabilitada) {
        Serial.printf("%lu,%d,%.4f,%.4f,%.4f,%d,%.4f,%d\n", (unsigned long)log.tempo, log.adc, log.altura, log.ref, log.vel, log.pwm, log.pwmI, (int)log.integralAtiva);
        return;
    }
    Serial.printf("%lu,%d,%.4f,%.4f,%.4f,%d\n",
        (unsigned long)log.tempo, log.adc, log.altura, log.ref, log.vel, log.pwm);
}

static void tarefaSerial(void *) {
    for (;;) {
        processarComandosSerial();

        Evento evento;
        while (xQueueReceive(filaEventos, &evento, 0) == pdPASS) {
            // Ao parar, imprime os logs pendentes antes do resumo.
            if (evento.tipo == 'p' || evento.tipo == 'f' || evento.tipo == 'l') {
                Log log;
                for (int i = 0; i < 32 && xQueueReceive(filaLogs, &log, 0) == pdPASS; i++) {
                    imprimirLogCSV(log);
                }
            }
            imprimirEvento(evento);
        }
        Log log;
        for (int i = 0; i < 8 && xQueueReceive(filaLogs, &log, 0) == pdPASS; i++) {
            imprimirLogCSV(log);
        }
        vTaskDelay(1);
    }
}

bool iniciarTarefaSerial() {
    const BaseType_t coreSerial = 1 - xPortGetCoreID();
    Serial.printf("Core controle: %d | Core Serial: %d\n", (int)xPortGetCoreID(), (int)coreSerial);
    return xTaskCreatePinnedToCore(tarefaSerial, "Serial", 4096, NULL, 1, NULL, coreSerial) == pdPASS;
}
