/* CHRONOS em C: porte do solver canônico (github.com/arielmb94/CHRONOS-MPC, commit 8bfab7c,
 * matlab/external/CHRONOS-MPC/solver/mpc_solve.m), restrito aos ingredientes do NMPC qLPV do Furuta:
 *
 *   dinâmica    s_{k+1} = A_k s_k + B_k u_k   (A_k, B_k por estágio: qLPV)
 *   custo       rastreamento dos estados (y = s, peso Qe), Δu (Rdu), terminal 2P (DLQR; P = 0 desliga)
 *   restrições  u e Δu duras; estados suaves (folga L1, peso qv); saídas y = C_k s + D_k u duras (opcional)
 *
 * Cada ingrediente de restrição liga/desliga como os has_* do original. Mesmas variáveis (s, su, u por
 * estágio), mesma recursão de Riccati (riccati_KKT_du.m), mesma busca de passo e mesmo critério de parada.
 * Matrizes em ordem de coluna (como no MATLAB); "página" k de um array 3D = bloco contíguo k.
 *
 * Não portado (não usado no projeto): custo de controle, saídas y ≠ s, custos e restrições customizados,
 * entradas conhecidas d. */
#ifndef CHRONOS_H
#define CHRONOS_H

#ifdef _WIN32
#define CHRONOS_API __declspec(dllexport)
#else
#define CHRONOS_API
#endif

#include "real.h"

typedef struct chronos chronos;

/* Opções do solver (init_mpc.m): t = 50, Beta = 0,75, min_l = 1e-6, eps = 1e-4, max_iter = 10,
 * slack_epsilon = 1e-3, eps_thknv = 1e-6. */
typedef struct {
    real t, Beta, min_l, eps, slack_epsilon, eps_thknv;
    int max_iter;
} chronos_opcoes;

/* Liga/desliga das restrições (sempre com os dois limites, mín. e máx.). */
typedef struct {
    int estado;   /* s_min <= s <= s_max, suave (qv_min, qv_max) */
    int u;        /* u_min <= u <= u_max, dura */
    int du;       /* du_min <= Δu <= du_max, dura */
    int ny;       /* saídas y = C s + D u por estágio (qLPV), y_min <= y <= y_max, duras; 0 = sem. Ver chronos_saida. */
} chronos_restricoes;

CHRONOS_API chronos_opcoes chronos_opcoes_padrao(void);

#ifdef CHRONOS_PERFIL
/* Perfil de tempo (furuta -bench no firmware): chronos_relogio devolve um contador crescente (ciclos da CPU no
 * ESP32; NULL = desligado, só um teste por etapa) e chronos_perfil acumula a diferença por etapa:
 *   QP (CHRONOS): 0 grad, 1 resíduos de igualdade, 2 de desigualdade, 3 elementos do KKT, 4 Riccati, 5 folgas,
 *                 6 lambda2, 7 busca de linha, 8 get_variables
 *   qlpv_mpc:     9 predição (A, B por estágio: ZOH/RK4/Euler), 10 rollout + folgas iniciais, 11 atualização dos ρ,
 *                 12 warm start (desloca a predição anterior + ρ inicial)
 *   controlador:  13 estimador de dθ2, 14 compensação do atraso */
#define CHRONOS_NPERFIL 16
extern unsigned (*chronos_relogio)(void);
extern long long chronos_perfil[CHRONOS_NPERFIL];
#define CHRONOS_T(i, expr)                                                    \
    do {                                                                      \
        unsigned (*r_)(void) = chronos_relogio;                               \
        if (r_) {                                                             \
            unsigned t_ = r_();                                               \
            expr;                                                             \
            chronos_perfil[i] += (unsigned)(r_() - t_);                       \
        } else {                                                              \
            expr;                                                             \
        }                                                                     \
    } while (0)
#else
#define CHRONOS_T(i, expr) expr
#endif

/* Cria o problema. Qe (nx×nx), Rdu (nu×nu), P (nx×nx, terminal; NULL = sem custo terminal).
 * Limites: vetores de tamanho nx (estado, qv) e nu (u, Δu); NULL nos desligados. */
CHRONOS_API chronos *chronos_cria(int nx, int nu, int N, chronos_opcoes op, chronos_restricoes rs,
                                  const real *Qe, const real *Rdu, const real *P,
                                  const real *s_min, const real *s_max,
                                  const real *qv_min, const real *qv_max,
                                  const real *u_min, const real *u_max,
                                  const real *du_min, const real *du_max);
CHRONOS_API void chronos_libera(chronos *c);

/* update_mpc_dynamics: A (nx×nx×N), B (nx×nu×N), página k = estágio k. */
CHRONOS_API void chronos_dinamica(chronos *c, const real *A, const real *B);
/* Peso do rastreamento por estágio e estado (nx×N, coluna k = estágio k, a última é o terminal; padrão 1).
 * O elemento (i, j) de Qe no estágio k é multiplicado por sqrt(w_ik w_jk). */
CHRONOS_API void chronos_peso_estagio(chronos *c, const real *w);
/* Restrição de saída (rs.ny > 0): y = C s + D u no par (estado, entrada) de cada estágio, y_min <= y <= y_max.
 * C (ny×nx×N), D (ny×nu×N), página k = estágio k, na mesma convenção de A e B: na página 0, s = s_prev (o estado
 * medido) e u = u_0; na página k >= 1, s = x(k|k-1) predito e u = u_k. Os limites valem em todos os estágios e
 * precisam estar definidos antes de chronos_inicializa. Sem página terminal (o último estado não tem entrada). */
CHRONOS_API void chronos_saida(chronos *c, const real *C, const real *D);
CHRONOS_API void chronos_saida_limites(chronos *c, const real *y_min, const real *y_max);
/* update_mpc_ter_ingredients: troca P (nx×nx); P = 0 desliga o custo terminal. */
CHRONOS_API void chronos_terminal(chronos *c, const real *P);

/* build_chronos_mpc: chute inicial (rollstates com u = u_prev saturado) e folgas iniciais. */
CHRONOS_API void chronos_inicializa(chronos *c, const real *s_prev, const real *u_prev);
/* initialize_inequality_slacks (reinit_slacks.m): folgas g, v coerentes com o u, su, s atuais. */
CHRONOS_API void chronos_reinicia_folgas(chronos *c, const real *s_prev, const real *u_prev);

/* mpc_solve: ref (nx×N), coluna k = referência do estágio k (a última também é a terminal).
 * Devolve o número de iterações; u0 (nu) recebe o primeiro controle. */
CHRONOS_API int chronos_resolve(chronos *c, const real *s_prev, const real *u_prev,
                                const real *ref, real *u0);

/* Acesso ao iterado (ordem de coluna): s (nx×N), u (nu×N), su (nu×N), g_0 (ng0), g_k (ngk×(N-1)),
 * g_ter (nter), v_k (nvk×(N-1)), v_ter (nter). */
CHRONOS_API real *chronos_s(chronos *c);
CHRONOS_API real *chronos_u(chronos *c);
CHRONOS_API real *chronos_su(chronos *c);
CHRONOS_API real *chronos_g_0(chronos *c);
CHRONOS_API real *chronos_g_k(chronos *c);
CHRONOS_API real *chronos_g_ter(chronos *c);
CHRONOS_API real *chronos_v_k(chronos *c);
CHRONOS_API real *chronos_v_ter(chronos *c);
/* Tamanhos: [ng0, ngk, nvk, nter]. */
CHRONOS_API void chronos_tamanhos(const chronos *c, int *n);

#endif
