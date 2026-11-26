// Operações longas do pêndulo (homing, -auto, calibrações, identificação, lote) numa tarefa própria, como uma máquina
// de estados (operacao.c). Os comandos do terminal só fazem o pedido e voltam na hora: o shell fica livre para o
// -stop, o -status e o painel do TraceView. O andamento e o resultado saem no log (saida_aviso / saida_erro).
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OP_LIVRE,          // nenhuma operação
    OP_ESPERA_PARAR,   // espera o pêndulo parar embaixo e zera o θ2 (θ2 = π)
    OP_HOMING,         // homing pelos fins de curso (malha em HOMING)
    OP_ZERO,           // zero do θ2 pela oscilação em θ1 = 0 (inclinacao.pontos; inclina.c)
    OP_INCLINA,        // varredura da mesa inteira (furuta -inclina)
    OP_CALIBRA,        // oscilação livre: zero do θ2 (furuta -calibra; ident.c)
    OP_IDENT,          // oscilação livre: I2 e mu2 (furuta -ident; ident.c)
    OP_EXCITA,         // excitação em malha aberta: [fisico] (furuta -excita; excitacao.c)
    OP_PARTIDA,        // escolhe o lado e liga o controle
    OP_ENSAIO,         // lote: espera o ensaio da rodada acabar
} op_estado;

typedef enum { PED_HOME, PED_AUTO, PED_INCLINA, PED_CALIBRA, PED_IDENT, PED_LOTE, PED_EXCITA } op_pedido;

void operacao_init(void);   // cria a tarefa (núcleo 0, abaixo da malha e da comunicação)

// Pede uma operação. arg: PED_IDENT = l2 [m]; PED_LOTE = nº de subidas; PED_EXCITA = nº de ensaios. dur: PED_LOTE = duração de cada uma [s].
// NULL se aceitou (a tarefa já começou), ou o motivo da recusa (outra operação ou ensaio rodando, argumento ruim).
const char *operacao_pede(op_pedido p, double arg, int dur);
// furuta -stop: interrompe a operação em andamento (desliga o driver se ela movia o braço). Volta na hora.
void operacao_aborta(void);
bool operacao_ocupada(void);
op_estado operacao_estado(void);
const char *operacao_nome(void);   // "livre" ou "<pedido>: <estado>", para o tópico maquina
const char *operacao_pedido_nome(op_pedido p);   // "home", "auto", ...

// Para os laços longos de inclina.c e ident.c: true depois de um operacao_aborta() (até a operação terminar).
bool operacao_abortada(void);

#ifdef __cplusplus
}
#endif
