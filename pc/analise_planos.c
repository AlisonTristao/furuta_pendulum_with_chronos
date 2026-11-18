/* Por que o acados (NLP com o modelo não linear exato) às vezes não sobe com o mesmo N6 do CHRONOS?
 *
 *   analise_planos.exe <config.ini> <saida.csv> [secao.chave=valor ...]
 *
 * Malha fechada com o acados, como o sim_acados.exe em ensaio.embarcado = 1. A cada passo, no MESMO estado e com
 * o mesmo u anterior que o acados viu, avalia no custo do NLP exato (mpc_acados_custo: rollout não linear + folgas):
 *   J_ac   a solução do acados (o que a malha aplica)
 *   J_ch   o plano do CHRONOS (uma sombra que roda em paralelo, com o próprio warm start)
 *   J_ac2  o acados partindo do plano do CHRONOS, com até 50 iterações (onde o NLP exato leva esse plano)
 * e o θ2 no fim do horizonte de cada plano (perto de 0: o plano sobe; perto de ±π: fica embaixo).
 * J_ch < J_ac quer dizer que o acados está num mínimo local pior que o plano do CHRONOS. */
#include "config.h"
#include "controlador.h"
#include "modelo.h"
#include "mpc_acados.h"
#include "planta.h"
#include "qlpv_mpc.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#endif

int main(int argc, char **argv)
{
#ifdef _WIN32
    SetConsoleOutputCP(65001);
#endif
    config cfg;
    const char *saida;
    if (argc < 3 || config_le_args(argc, argv, &cfg, &saida) || !saida) {
        fprintf(stderr, "uso: %s <config.ini> <saida.csv> [secao.chave=valor ...]\n", argv[0]);
        return 2;
    }
    cfg.mpc.solver = MPC_ACADOS;
    cfg.e.embarcado = 1;
    const ensaio *e = &cfg.e;
    planta p;
    planta_cria(&p, &cfg);
    controlador ctl;
    if (controlador_cria(&ctl, &cfg, p.x)) return 1;
    int N = ctl.cfg.mpc.Np;
    /* sombra do CHRONOS, avaliador e acados partindo do plano do CHRONOS: a configuração do controlador (θ1 do
     * homing já aplicado) */
    mpc_config mch = ctl.cfg.mpc, mev = ctl.cfg.mpc, m2 = ctl.cfg.mpc;
    mch.solver = MPC_CHRONOS;
    m2.l_max = 50;
    mpc *sh = mpc_cria(&mch, &ctl.m, p.x, 0), *ev = mpc_cria(&mev, &ctl.m, p.x, 0), *c2 = mpc_cria(&m2, &ctl.m, p.x, 0);
    if (!sh || !ev || !c2) return 1;
    mpc_acados *aev = mpc_ac(ev), *ac2 = mpc_ac(c2);

    FILE *out = fopen(saida, "w");
    fprintf(out, "t,theta2_real,u,J_ac,J_ch,J_ac2,th2N_ac,th2N_ch,th2N_ac2,conv_ac,conv_ac2,it_ac2\n");
    double xm[4] = {p.xm[0], p.xm[1], p.xm[2], p.xm[3]};
    int K = (int)lround(e->duracao / e->Ts), menor = 0, n = 0;
    for (int k = 0; k < K; k++) {
        double t = k * e->Ts, xv[4] = {xm[0], xm[1], xm[2], xm[3]};
        mpc_info in, insh, in2;
        double a = controlador_passo(&ctl, xv, t, &in);
        real x[4], ref[4], up;
        mpc_ultima_entrada(ctl.c, x, ref, &up);
        double xd[4] = {x[0], x[1], x[2], x[3]}, rd[4] = {ref[0], ref[1], ref[2], ref[3]};
        mpc_passo(sh, xd, rd, &insh);
        real Uac[64], Uch[64], U2[64], S[256];
        memcpy(Uac, mpc_U(ctl.c), N * sizeof(real));
        memcpy(Uch, mpc_U(sh), N * sizeof(real));
        double Jac = mpc_acados_custo(aev, x, up, ref, Uac, S), th_ac = S[4 * (N - 1) + 1];
        double Jch = mpc_acados_custo(aev, x, up, ref, Uch, S), th_ch = S[4 * (N - 1) + 1];
        memcpy(U2, Uch, N * sizeof(real));        /* S = rollout não linear do plano do CHRONOS */
        mpc_acados_passo(ac2, x, up, ref, U2, S, &in2);
        double J2 = mpc_acados_custo(aev, x, up, ref, U2, S), th_2 = S[4 * (N - 1) + 1];
        fprintf(out, "%.2f,%.4f,%.4f,%.6g,%.6g,%.6g,%.3f,%.3f,%.3f,%d,%d,%d\n", t, p.x[1], ctl.u, Jac, Jch, J2, th_ac,
                th_ch, th_2, in.convergiu, in2.convergiu, in2.n_qp);
        n++, menor += Jch < Jac;
        planta_passo(&p, a);
        for (int i = 0; i < 4; i++) xm[i] = p.xm[i];
    }
    fclose(out);
    printf("passos %d | plano do CHRONOS mais barato no NLP exato que a solução do acados em %d (%.0f%%)\n", n, menor,
           100.0 * menor / n);
    return 0;
}
