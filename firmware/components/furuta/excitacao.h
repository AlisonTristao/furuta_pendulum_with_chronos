// Identificação do pêndulo por excitação em malha aberta (excitacao.c, comum/excita.h): furuta -excita <n>, pela
// tarefa da operação (operacao.c), e o uso do resultado (-excita_usa, -excita_grava, -excita_esquece).
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// n ensaios (1..20) de excita.duracao s cada, braço no meio do curso (precisa do homing). Bloqueia; o -stop
// interrompe. Imprime cada ensaio, o combinado e o [fisico] identificado. NULL se deu certo, ou o motivo.
const char *excitacao_roda(int n);
// Passa o [fisico] identificado pelo último -excita para a configuração em uso (grava: também na flash).
const char *excitacao_usa(bool grava);

#ifdef __cplusplus
}
#endif
