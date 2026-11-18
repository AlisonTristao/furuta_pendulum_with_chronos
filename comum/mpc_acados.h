/* NMPC do Furuta no acados, com o modelo não linear completo (mpc.solver = acados). Mesmo problema de otimização do
 * CHRONOS (pesos por estágio, terminal 2P, Δu, folgas L1, passo variável), trocando o qLPV pela dinâmica de
 * modelo_ode integrada por RK4 em cada estágio. Código gerado por comum/acados/gera.py (estrutura: N, subpassos);
 * os valores vêm do mpc_config na criação. Usado por qlpv_mpc.c (mpc_cria/mpc_passo), que faz o warm start.
 * Compilado só com -DUSA_ACADOS. */
#ifndef MPC_ACADOS_H
#define MPC_ACADOS_H

#include "qlpv_mpc.h"

typedef struct mpc_acados mpc_acados;

/* h: duração de cada estágio (N; NULL = Ts); w: peso do rastreamento por estágio e estado (4×N, coluna k = estado
 * x(k+1); NULL = 1); Pterm: matriz do DLQR (4×4, coluna; o custo terminal é 2P, como no CHRONOS) ou NULL.
 * NULL se o código gerado não tem o mesmo N. */
mpc_acados *mpc_acados_cria(const mpc_config *cfg, const modelo *m, const real *h, const real *w, const real *Pterm);
void mpc_acados_libera(mpc_acados *a);

/* Um passo: x medido, u_prev (o u aplicado), ref (4). U (N) e S (4×N, coluna k = x(k+1)) entram como chute inicial
 * e saem com a solução. info: n_qp = iterações SQP, n_it = iterações dos QPs somadas, dP = maior resíduo do KKT. */
void mpc_acados_passo(mpc_acados *a, const real x[4], real u_prev, const real ref[4], real *U, real *S,
                      mpc_info *info);

/* Custo do NLP (com o modelo não linear exato) da sequência U a partir de x: simula U com o mesmo RK4 do código
 * gerado, põe as folgas mínimas e avalia o custo. S (4×N, ou NULL) recebe o rollout. Para comparar planos (por
 * exemplo, o do CHRONOS) no mesmo problema. Sobrescreve o iterado do solver. */
double mpc_acados_custo(mpc_acados *a, const real x[4], real u_prev, const real ref[4], const real *U, real *S);

/* Tempo máximo do SQP [s] (orçamento do embarcado; 0 = sem limite). */
void mpc_acados_tempo_max(mpc_acados *a, double s);

#endif
