#include "mpc_acados.h"

#include <stddef.h>

#ifdef USA_ACADOS

#include "acados/utils/types.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_furuta.h"
#include "furuta_gerado.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NX FURUTA_NX   /* 5: θ1, θ2, dθ1, dθ2, u_ant */
#define NY FURUTA_NY   /* 5: estados e u − u_ant */
#define NPAR FURUTA_NP /* 10: α, β, γ, δ, η, μ1, μ2, h, α_r, μ1_r */
#define QV_ACEL 1e3     /* peso L1 da folga de |θ̈1| <= a_max [por rad/s²] (restrição suave) */
#define QV_TAU 1e5      /* peso L1 da folga de |τ| <= tau_max [por N·m] (restrição suave) */

struct mpc_acados {
    furuta_solver_capsule *cap;
    ocp_nlp_config *config;
    ocp_nlp_dims *dims;
    ocp_nlp_in *in;
    ocp_nlp_out *out;
    ocp_nlp_solver *solver;
    void *opts;
    int N;
    modelo m;                    /* para o rollout de mpc_acados_custo */
    double h[FURUTA_N];          /* duração de cada estágio */
    double lbx[3], ubx[3];       /* limites suaves (θ1, dθ1, dθ2) */
};

static void custo_set(mpc_acados *a, int k, const char *campo, double *v)
{
    ocp_nlp_cost_model_set(a->config, a->dims, a->in, k, campo, v);
}

static void restr_set(mpc_acados *a, int k, const char *campo, double *v)
{
    ocp_nlp_constraints_model_set(a->config, a->dims, a->in, a->out, k, campo, v);
}

mpc_acados *mpc_acados_cria(const mpc_config *cfg, const modelo *m, const real *h, const real *w, const real *Pterm)
{
    int N = cfg->Np;
    if (N != FURUTA_N) {
        fprintf(stderr, "mpc_acados: código gerado com N = %d, mpc.Np = %d (rode comum/acados/gera.py --N %d)\n",
                FURUTA_N, N, N);
        return NULL;
    }
    mpc_acados *a = (mpc_acados *)calloc(1, sizeof(mpc_acados));
    a->N = N;
    a->m = *m;
    for (int k = 0; k < N; k++) a->h[k] = h ? (double)h[k] : m->Ts;
    a->cap = furuta_acados_create_capsule();
    if (furuta_acados_create(a->cap)) {
        fprintf(stderr, "mpc_acados: furuta_acados_create falhou\n");
        mpc_acados_libera(a);
        return NULL;
    }
    a->config = furuta_acados_get_nlp_config(a->cap);
    a->dims = furuta_acados_get_nlp_dims(a->cap);
    a->in = furuta_acados_get_nlp_in(a->cap);
    a->out = furuta_acados_get_nlp_out(a->cap);
    a->solver = furuta_acados_get_nlp_solver(a->cap);
    a->opts = furuta_acados_get_nlp_opts(a->cap);

    /* parâmetros: modelo e duração do estágio */
    for (int k = 0; k <= N; k++) {
        int j = k < N ? k : N - 1;
        double p[NPAR] = {m->alpha, m->beta, m->gamma, m->delta, m->eta, m->mu1, m->mu2, h ? h[j] : m->Ts, m->alpha_r, m->mu1_r};
        furuta_acados_update_params(a->cap, k, p, NPAR);
    }
    /* custo: estágio k (1..N-1) pesa x_k com o peso do estado x(k) do CHRONOS (coluna k-1 de w); o estágio 0 só Δu
     * (x_0 é fixo). Terminal: peso do último estágio + 2P. */
    for (int k = 0; k < N; k++) {
        double W[NY * NY] = {0};
        for (int i = 0; i < 4 && k > 0; i++) W[i * (NY + 1)] = cfg->Q[i] * (w ? w[4 * (k - 1) + i] : 1);
        W[NY * NY - 1] = cfg->Rdu;
        custo_set(a, k, "W", W);
    }
    double We[16] = {0};
    for (int i = 0; i < 4; i++) We[i * 5] = cfg->Q[i] * (w ? w[4 * (N - 1) + i] : 1);
    if (Pterm)
        for (int i = 0; i < 16; i++) We[i] += 2 * Pterm[i];
    custo_set(a, N, "W", We);
    /* folgas L1 de θ1, dθ1, dθ2 (estágios 1..N), sem termo quadrático */
    /* e a de |θ̈1| <= a_max (estágios 0..N-1, peso QV_ACEL): na ordem do acados, [θ1, dθ1, dθ2, θ̈1] em 1..N-1,
     * [θ̈1] em 0 e [θ1, dθ1, dθ2] em N (comum/acados/gera.py) */
    double z[5] = {cfg->qv_theta1, cfg->qv_dtheta, cfg->qv_dtheta, QV_ACEL, QV_TAU}, zero[5] = {0, 0, 0, 0, 0};
    for (int k = 1; k <= N; k++) {
        custo_set(a, k, "zl", z), custo_set(a, k, "zu", z);
        custo_set(a, k, "Zl", zero), custo_set(a, k, "Zu", zero);
    }
    custo_set(a, 0, "zl", z + 3), custo_set(a, 0, "zu", z + 3);
    custo_set(a, 0, "Zl", zero), custo_set(a, 0, "Zu", zero);
    /* restrições: u e Δu duras (0..N-1); θ1, dθ1, dθ2 suaves (1..N) */
    double umin = cfg->u_min, umax = cfg->u_max, dumin = cfg->du_min, dumax = cfg->du_max;
    double lbx[3] = {cfg->theta1_min, -cfg->dtheta_max, -cfg->dtheta_max};
    double ubx[3] = {cfg->theta1_max, cfg->dtheta_max, cfg->dtheta_max};
    /* |θ̈1| <= a_max: a θ̈1 do modelo no início do estágio (o modelo_acel_braco do CHRONOS), dura; 0 = sem */
    /* |τ| <= tau_max: o τ do motor (modelo_saidas, exato), suave; 0 = sem */
    double hhi[2] = {cfg->a_max > 0 ? (double)cfg->a_max : 1e6, cfg->tau_max > 0 ? (double)cfg->tau_max : 1e6};
    double hlo[2] = {-hhi[0], -hhi[1]};
    for (int k = 0; k < N; k++) {
        restr_set(a, k, "lbu", &umin), restr_set(a, k, "ubu", &umax);
        restr_set(a, k, "lg", &dumin), restr_set(a, k, "ug", &dumax);
        restr_set(a, k, "lh", hlo), restr_set(a, k, "uh", hhi);
    }
    for (int k = 1; k <= N; k++) restr_set(a, k, "lbx", lbx), restr_set(a, k, "ubx", ubx);
    memcpy(a->lbx, lbx, sizeof(lbx)), memcpy(a->ubx, ubx, sizeof(ubx));
    /* SQP: até l_max iterações (o papel do laço dos ρ) e tolerância acados_tol */
    int it = cfg->l_max;
    double tol = cfg->acados_tol > 0 ? cfg->acados_tol : 1e-6;
    ocp_nlp_solver_opts_set(a->config, a->opts, "max_iter", &it);    ocp_nlp_solver_opts_set(a->config, a->opts, "tol_stat", &tol);
    ocp_nlp_solver_opts_set(a->config, a->opts, "tol_eq", &tol);
    ocp_nlp_solver_opts_set(a->config, a->opts, "tol_ineq", &tol);
    ocp_nlp_solver_opts_set(a->config, a->opts, "tol_comp", &tol);
    /* Levenberg-Marquardt: soma lm·I à Hessiana de Gauss-Newton. Sem ele o passo cheio do SQP diverge até no
     * equilíbrio (passos de norma ~20 no 1º QP); lm = 1 converge */
    double lm = cfg->acados_lm;
    ocp_nlp_solver_opts_set(a->config, a->opts, "levenberg_marquardt", &lm);
    return a;
}

void mpc_acados_libera(mpc_acados *a)
{
    if (!a) return;
    if (a->cap) {
        if (a->solver) furuta_acados_free(a->cap);
        furuta_acados_free_capsule(a->cap);
    }
    free(a);
}

void mpc_acados_tempo_max(mpc_acados *a, double s)
{
    ocp_nlp_solver_opts_set(a->config, a->opts, "timeout_max_time", &s);
}

void mpc_acados_passo(mpc_acados *a, const real x[4], real u_prev, const real ref[4], real *U, real *S,
                      mpc_info *info)
{
    int N = a->N;
    double x0[NX] = {x[0], x[1], x[2], x[3], u_prev};
    restr_set(a, 0, "lbx", x0), restr_set(a, 0, "ubx", x0);
    double yref[NY] = {ref[0], ref[1], ref[2], ref[3], 0};
    for (int k = 0; k < N; k++) custo_set(a, k, "yref", yref);
    custo_set(a, N, "yref", yref);
    /* chute: x_0 = (x, u_prev); x_k = (S_{k-1}, U_{k-1}); u_k = U_k */
    ocp_nlp_out_set(a->config, a->dims, a->out, a->in, 0, "x", x0);
    for (int k = 0; k < N; k++) {
        double xk[NX] = {S[4 * k], S[4 * k + 1], S[4 * k + 2], S[4 * k + 3], U[k]}, uk = U[k];
        ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k + 1, "x", xk);
        ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k, "u", &uk);
    }

    int st = furuta_acados_solve(a->cap);
    if (st == ACADOS_QP_FAILURE || st == ACADOS_MINSTEP) {
        /* o QP falhou (N grande, chute ruim depois de uma falha): sem isso o iterado quebrado vira o chute do
         * passo seguinte e o QP não volta mais (simulação N40: falha em todo passo a partir do 5º). Recomeça a
         * frio: memória do QP zerada, x parado em x0 e u = 0 no horizonte */
        furuta_acados_reset(a->cap, 1, 0, 0, 0);
        double u0 = 0;
        for (int k = 0; k <= N; k++) {
            ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k, "x", x0);
            if (k < N) ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k, "u", &u0);
        }
        st = furuta_acados_solve(a->cap);
    }
#ifndef ESP_PLATFORM
    if (getenv("ACADOS_STATUS")) fprintf(stderr, "st %d\n", st);
#endif

    int fin = st != ACADOS_NAN_DETECTED;
    for (int k = 0; k < N; k++) {
        double uk, xk[NX];
        ocp_nlp_out_get(a->config, a->dims, a->out, k, "u", &uk);
        ocp_nlp_out_get(a->config, a->dims, a->out, k + 1, "x", xk);
        U[k] = (real)uk;
        for (int i = 0; i < 4; i++) S[4 * k + i] = (real)xk[i];
        fin = fin && isfinite(uk);
        for (int i = 0; i < 4; i++) fin = fin && isfinite(xk[i]);
    }
    if (info) {
        int iter = 0, sm = 0, sn = 0;
        double *stat = NULL, r, rmax = 0;
        ocp_nlp_get(a->solver, "sqp_iter", &iter);
        ocp_nlp_get(a->solver, "stat_m", &sm);
        ocp_nlp_get(a->solver, "stat_n", &sn);
        ocp_nlp_get(a->solver, "stat", &stat);
        info->n_qp = iter;
        info->n_it = 0;
        for (int i = 1; i <= iter && i < sm; i++) info->n_it += (int)stat[sn * i + 5];
        const char *res[] = {"res_stat", "res_eq", "res_ineq", "res_comp"};
        for (int i = 0; i < 4; i++) ocp_nlp_get(a->solver, res[i], &r), rmax = fmax(rmax, r);
        info->dP = (real)rmax;
        info->convergiu = st == ACADOS_SUCCESS;
        info->finito = fin;
        info->cortado = st == ACADOS_TIMEOUT;
    }
    if (!fin) {   /* depois de NaN: zera o iterado e a memória do QP; o próximo chute parte de x parado */
        furuta_acados_reset(a->cap, 1, 0, 0, 0);
        for (int k = 0; k < N; k++) {
            U[k] = 0;
            for (int i = 0; i < 4; i++) S[4 * k + i] = x[i];
        }
    }
}

double mpc_acados_custo(mpc_acados *a, const real x[4], real u_prev, const real ref[4], const real *U, real *S)
{
    int N = a->N;
    static const int ib[3] = {0, 2, 3};
    double x0[NX] = {x[0], x[1], x[2], x[3], u_prev}, xk[4] = {x[0], x[1], x[2], x[3]};
    double yref[NY] = {ref[0], ref[1], ref[2], ref[3], 0};
    restr_set(a, 0, "lbx", x0), restr_set(a, 0, "ubx", x0);
    for (int k = 0; k < N; k++) custo_set(a, k, "yref", yref);
    custo_set(a, N, "yref", yref);
    ocp_nlp_out_set(a->config, a->dims, a->out, a->in, 0, "x", x0);
    modelo mk = a->m;
    for (int k = 0; k < N; k++) {
        mk.Ts = a->h[k];
        modelo_passo(&mk, xk, (double)U[k], FURUTA_NSUB);   /* o mesmo RK4 do código gerado */
        double xn[NX] = {xk[0], xk[1], xk[2], xk[3], U[k]}, uk = U[k], sl[3], su[3];
        for (int i = 0; i < 3; i++) {   /* folgas mínimas que satisfazem os limites suaves */
            sl[i] = fmax(0, a->lbx[i] - xk[ib[i]]);
            su[i] = fmax(0, xk[ib[i]] - a->ubx[i]);
        }
        ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k + 1, "x", xn);
        ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k, "u", &uk);
        ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k + 1, "sl", sl);
        ocp_nlp_out_set(a->config, a->dims, a->out, a->in, k + 1, "su", su);
        if (S)
            for (int i = 0; i < 4; i++) S[4 * k + i] = (real)xk[i];
    }
    double c = 0;
    ocp_nlp_eval_cost(a->solver, a->in, a->out);
    ocp_nlp_get(a->solver, "cost_value", &c);
    return c;
}

#else

double mpc_acados_custo(mpc_acados *a, const real x[4], real u_prev, const real ref[4], const real *U, real *S)
{
    (void)a, (void)x, (void)u_prev, (void)ref, (void)U, (void)S;
    return NAN;
}

mpc_acados *mpc_acados_cria(const mpc_config *cfg, const modelo *m, const real *h, const real *w, const real *Pterm)
{
    (void)cfg, (void)m, (void)h, (void)w, (void)Pterm;
    return NULL;   /* compilado sem acados */
}
void mpc_acados_libera(mpc_acados *a) { (void)a; }
void mpc_acados_tempo_max(mpc_acados *a, double s) { (void)a, (void)s; }
void mpc_acados_passo(mpc_acados *a, const real x[4], real u_prev, const real ref[4], real *U, real *S,
                      mpc_info *info)
{
    (void)a, (void)x, (void)u_prev, (void)ref, (void)U, (void)S, (void)info;
}

#endif
