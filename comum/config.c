#include "config.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void padroes(config *c)
{
    /* pêndulo real com as peças novas (01/12/2026): L1, m2, l2 medidos, I2 do ident (ver furuta.ini); I1 e mu1 =
     * braço virtual do artigo. O modelo do artigo CHRONOS (LPVS27) está em
     * artigo_figuras/simulacao_c/rodar.py (ART). */
    c->f = (fisico){.m2 = 0.0133, .L1 = 0.073, .l2 = 0.084, .I1 = 0.005, .I2 = 3.30e-05,
                    .mu1 = 0.001, .mu2 = 1.4094e-04, .g = 9.81, .I1_real = 2.6e-4, .mu1_real = 0};
    c->mpc = mpc_config_artigo();
    ensaio e = {0};
    e.Ts = 0.02;
    e.duracao = 10;
    e.t_degrau = 1e9;
    e.esc_L1 = e.esc_l2 = e.esc_I2 = 1;
    e.t_disturbio = 1e9;
    e.x0[1] = 3.14159265358979;
    e.rk4_sub = 10;
    strcpy(e.porta, "COM7");
    e.margem_theta1 = 0.0;
    e.usa_limite_homing = 1;
    e.theta2_aborta = 60;
    e.janela_equilibrio = 0.15;
    e.est_L1 = 0.5;
    e.est_L2 = 20;
    e.lado = 1;
    e.impulso_a = 15;
    e.impulso_ms = 300;
    e.subida_vies = 0;
    e.reref = 0;
    e.reref_angulo = 0.26;
    e.banda_th2 = 0.02;
    e.banda_dth2 = 0.1;
    e.banda_dth1 = 0;
    e.repouso = 1;
    e.repouso_dth1 = 0.3;
    e.repouso_a = 1.5;
    e.repouso_solta = 1;
    e.trim_tau = 8;
    e.trim_max = 0.06;
    e.trim_janela = 0.15;
    e.trim_rampa = 2;
    e.incl_pontos = 7;
    e.incl_grava = 5;
    e.incl_amplitude = 1.0;
    e.incl_ciclos = 3;
    e.exc_duracao = 10;
    e.exc_amplitude = 0.8;
    e.exc_f_min = 0.5;
    e.exc_f_max = 3;
    e.exc_curso = 0.8;
    e.exc_componentes = 10;
    c->e = e;
}

static char *apara(char *s)
{
    while (isspace((unsigned char)*s)) s++;
    char *f = s + strlen(s);
    while (f > s && isspace((unsigned char)f[-1])) *--f = '\0';
    return s;
}

/* "a, b, c" -> até n números */
static int lista(const char *v, double *out, int n)
{
    int k = 0;
    char *p = (char *)v, *fim;
    while (k < n) {
        out[k] = strtod(p, &fim);
        if (fim == p) break;
        k++;
        p = fim;
        while (*p == ',' || isspace((unsigned char)*p)) p++;
    }
    return k;
}

static int aplica(config *c, const char *sec, const char *k, const char *v)
{
    double d = atof(v);
#define NUM(S, K, DST)                                    \
    if (!strcmp(sec, S) && !strcmp(k, K)) {               \
        DST = d;                                          \
        return 0;                                         \
    }
#define INT(S, K, DST)                                    \
    if (!strcmp(sec, S) && !strcmp(k, K)) {               \
        DST = atoi(v);                                    \
        return 0;                                         \
    }
    NUM("fisico", "m2", c->f.m2) NUM("fisico", "L1", c->f.L1) NUM("fisico", "l2", c->f.l2)
    NUM("fisico", "I1", c->f.I1) NUM("fisico", "I2", c->f.I2) NUM("fisico", "mu1", c->f.mu1)
    NUM("fisico", "mu2", c->f.mu2) NUM("fisico", "g", c->f.g)
    NUM("fisico", "I1_real", c->f.I1_real) NUM("fisico", "mu1_real", c->f.mu1_real)
    NUM("mpc", "tau_max", c->mpc.tau_max) NUM("mpc", "a_max", c->mpc.a_max)

    INT("mpc", "Np", c->mpc.Np) NUM("mpc", "Rdu", c->mpc.Rdu)
    NUM("mpc", "u_min", c->mpc.u_min) NUM("mpc", "u_max", c->mpc.u_max)
    NUM("mpc", "du_min", c->mpc.du_min) NUM("mpc", "du_max", c->mpc.du_max)
    NUM("mpc", "theta1_min", c->mpc.theta1_min) NUM("mpc", "theta1_max", c->mpc.theta1_max)
    NUM("mpc", "dtheta_max", c->mpc.dtheta_max) NUM("mpc", "qv_theta1", c->mpc.qv_theta1)
    NUM("mpc", "qv_dtheta", c->mpc.qv_dtheta) INT("mpc", "rho_avg", c->mpc.rho_avg)
    INT("mpc", "terminal_dlqr", c->mpc.terminal_dlqr) NUM("mpc", "Ru_lqr", c->mpc.Ru_lqr)
    INT("mpc", "l_max", c->mpc.l_max) NUM("mpc", "eps_rho", c->mpc.eps_rho)
    INT("mpc", "max_iter", c->mpc.op.max_iter) NUM("mpc", "t_barreira", c->mpc.op.t)
    NUM("mpc", "eps", c->mpc.op.eps) NUM("mpc", "peso_exp", c->mpc.peso_exp) NUM("mpc", "horizonte", c->mpc.horizonte)
    NUM("mpc", "acados_tol", c->mpc.acados_tol) NUM("mpc", "acados_lm", c->mpc.acados_lm)
    if (!strcmp(sec, "mpc") && !strcmp(k, "solver")) {          /* chronos | acados */
        if (!strcmp(v, "chronos")) c->mpc.solver = MPC_CHRONOS;
        else if (!strcmp(v, "acados")) c->mpc.solver = MPC_ACADOS;
        else return -1;
        return 0;
    }
    if (!strcmp(sec, "mpc") && !strcmp(k, "discretizacao")) {   /* zoh | rk4 | euler */
        if (!strcmp(v, "zoh")) c->mpc.discretizacao = MODELO_ZOH;
        else if (!strcmp(v, "rk4")) c->mpc.discretizacao = MODELO_RK4;
        else if (!strcmp(v, "euler")) c->mpc.discretizacao = MODELO_EULER;
        else return -1;
        return 0;
    }
    if (!strcmp(sec, "mpc") && (!strcmp(k, "Q") || !strcmp(k, "peso_exp_estados"))) {
        double t[4];
        if (lista(v, t, 4) != 4) return -1;
        real *dst = !strcmp(k, "Q") ? c->mpc.Q : c->mpc.peso_exp_estados;   /* real: float no controlador do ESP32 */
        for (int i = 0; i < 4; i++) dst[i] = (real)t[i];
        return 0;
    }

    NUM("ensaio", "Ts", c->e.Ts) NUM("ensaio", "duracao", c->e.duracao)
    NUM("ensaio", "theta1_ref", c->e.theta1_ref) NUM("ensaio", "t_degrau", c->e.t_degrau)
    NUM("ensaio", "theta1_degrau", c->e.theta1_degrau) NUM("ensaio", "margem_theta1", c->e.margem_theta1)
    INT("ensaio", "usa_limite_homing", c->e.usa_limite_homing) NUM("ensaio", "dtheta2_aborta", c->e.theta2_aborta)
    NUM("ensaio", "janela_equilibrio", c->e.janela_equilibrio)
    INT("ensaio", "estimador", c->e.estimador) NUM("ensaio", "est_L1", c->e.est_L1) NUM("ensaio", "est_L2", c->e.est_L2)
    NUM("ensaio", "comp_atraso_ms", c->e.comp_atraso_ms) INT("ensaio", "embarcado", c->e.embarcado)
    INT("ensaio", "lado", c->e.lado) INT("ensaio", "lado_auto", c->e.lado_auto) NUM("ensaio", "impulso_a", c->e.impulso_a) NUM("ensaio", "impulso_ms", c->e.impulso_ms)
    NUM("ensaio", "subida_vies", c->e.subida_vies)
    INT("ensaio", "reref", c->e.reref) NUM("ensaio", "reref_angulo", c->e.reref_angulo)
    NUM("ensaio", "banda_th2", c->e.banda_th2) NUM("ensaio", "banda_dth2", c->e.banda_dth2)
    NUM("ensaio", "banda_dth1", c->e.banda_dth1)
    INT("ensaio", "repouso", c->e.repouso) NUM("ensaio", "repouso_dth1", c->e.repouso_dth1)
    NUM("ensaio", "repouso_a", c->e.repouso_a) INT("ensaio", "repouso_solta", c->e.repouso_solta)
    if (!strcmp(sec, "ensaio") && !strcmp(k, "modo")) {
        if (strcmp(v, "equilibrio") && strcmp(v, "swingup")) return -1;
        c->e.equilibrio = !strcmp(v, "equilibrio");
        return 0;
    }
    if (!strcmp(sec, "ensaio") && !strcmp(k, "porta")) {
        snprintf(c->e.porta, sizeof(c->e.porta), "%s", v);
        return 0;
    }

    INT("trim", "liga", c->e.trim) NUM("trim", "tau", c->e.trim_tau) NUM("trim", "max", c->e.trim_max)
    NUM("trim", "janela", c->e.trim_janela) NUM("trim", "valor", c->e.trim_valor)
    NUM("trim", "rampa", c->e.trim_rampa)

    INT("inclinacao", "pontos", c->e.incl_pontos) NUM("inclinacao", "grava", c->e.incl_grava)
    NUM("inclinacao", "amplitude", c->e.incl_amplitude)
    INT("inclinacao", "ciclos", c->e.incl_ciclos) NUM("inclinacao", "seno", c->e.incl_seno)
    NUM("inclinacao", "cosseno", c->e.incl_cosseno)

    NUM("excita", "duracao", c->e.exc_duracao) NUM("excita", "amplitude", c->e.exc_amplitude)
    NUM("excita", "f_min", c->e.exc_f_min) NUM("excita", "f_max", c->e.exc_f_max)
    NUM("excita", "curso", c->e.exc_curso) INT("excita", "componentes", c->e.exc_componentes)

    NUM("sim", "t_disturbio", c->e.t_disturbio) NUM("sim", "u_disturbio", c->e.u_disturbio)
    NUM("sim", "dur_disturbio", c->e.dur_disturbio) NUM("sim", "tc2", c->e.tc2) NUM("sim", "offset_th2", c->e.offset_th2)
    INT("sim", "rk4_sub", c->e.rk4_sub) INT("sim", "inclinacao", c->e.incl_planta)
    INT("sim", "planta_acel", c->e.planta_acel) NUM("sim", "obs_hz", c->e.obs_hz)
    NUM("sim", "atraso_ms", c->e.atraso_ms) INT("sim", "bits_enc", c->e.bits_enc)
    NUM("sim", "ruido_enc", c->e.ruido_enc) NUM("sim", "passos_rev", c->e.passos_rev)
    NUM("sim", "a_max", c->e.a_max_fw) NUM("sim", "v_max", c->e.v_max_fw) NUM("sim", "limite_sw", c->e.limite_fw)
    INT("sim", "estatico", c->e.estatico) NUM("sim", "f_motor", c->e.f_motor) NUM("sim", "zeta_motor", c->e.zeta_motor)
    NUM("sim", "esc_L1", c->e.esc_L1) NUM("sim", "esc_l2", c->e.esc_l2) NUM("sim", "esc_I2", c->e.esc_I2)
    NUM("sim", "mu2_planta", c->e.mu2_planta) INT("sim", "semente", c->e.semente)
    NUM("sim", "ripple_passo", c->e.ripple_passo) NUM("sim", "degrau_graus", c->e.degrau_graus)
    if (!strcmp(sec, "sim") && !strcmp(k, "x0")) return lista(v, c->e.x0, 4) == 4 ? 0 : -1;
#undef NUM
#undef INT
    return -1;
}

/* Pêndulo = haste uniforme (massa mh, comprimento L, do eixo à ponta) + massa pontual mp na ponta:
 * m2 = mh + mp, l2 = centro de massa, I2 em torno do centro de massa. */
static void pendulo_composto(fisico *f, double mh, double L, double mp)
{
    f->m2 = mh + mp;
    f->l2 = (mh * L / 2 + mp * L) / f->m2;
    double dh = L / 2 - f->l2, dp = L - f->l2;
    f->I2 = mh * L * L / 12 + mh * dh * dh + mp * dp * dp;
}

typedef struct {
    char sec[32];
    int erros, tem_geo;
    double geo[3];   /* m_haste, L_haste, m_ponta */
} leitor;

/* Uma linha do .ini. nome = NULL: não imprime os erros (firmware), só conta. */
static void le_linha(config *c, leitor *l, char *linha, const char *nome)
{
    char *p = strpbrk(linha, ";#");
    if (p) *p = '\0';
    p = apara(linha);
    if (!*p) return;
    if (*p == '[') {
        char *f = strchr(p, ']');
        if (f) *f = '\0';
        snprintf(l->sec, sizeof(l->sec), "%s", apara(p + 1));
        return;
    }
    char *ig = strchr(p, '=');
    if (!ig) return;
    *ig = '\0';
    char *k = apara(p), *v = apara(ig + 1);
    if (!strcmp(l->sec, "pendulo")) {            /* geometria: calcula m2, l2, I2 no fim */
        if (!strcmp(k, "m_haste")) l->geo[0] = atof(v), l->tem_geo = 1;
        else if (!strcmp(k, "L_haste")) l->geo[1] = atof(v), l->tem_geo = 1;
        else if (!strcmp(k, "m_ponta")) l->geo[2] = atof(v), l->tem_geo = 1;
        else {
            if (nome) fprintf(stderr, "%s: chave desconhecida: [%s] %s\n", nome, l->sec, k);
            l->erros++;
        }
        return;
    }
    if (aplica(c, l->sec, k, v)) {
        if (nome) fprintf(stderr, "%s: chave desconhecida ou valor inválido: [%s] %s = %s\n", nome, l->sec, k, v);
        l->erros++;
    }
}

static int fim_leitura(config *c, const leitor *l)
{
    if (l->tem_geo) pendulo_composto(&c->f, l->geo[0], l->geo[1], l->geo[2]);
    return l->erros ? -1 : 0;
}

int config_le(const char *arquivo, config *c)
{
    padroes(c);
    if (!arquivo) return 0;
    FILE *fp = fopen(arquivo, "r");
    if (!fp) {
        fprintf(stderr, "não abriu %s\n", arquivo);
        return -1;
    }
    char linha[256];
    leitor l = {"", 0, 0, {0, 0, 0}};
    while (fgets(linha, sizeof(linha), fp)) le_linha(c, &l, linha, arquivo);
    fclose(fp);
    return fim_leitura(c, &l);
}

int config_le_texto(const char *texto, size_t n, config *c)
{
    padroes(c);
    char linha[256];
    leitor l = {"", 0, 0, {0, 0, 0}};
    size_t i = 0;
    while (i < n && texto[i]) {
        size_t k = 0;
        while (i < n && texto[i] && texto[i] != '\n') {
            if (k < sizeof(linha) - 1) linha[k++] = texto[i];
            i++;
        }
        if (i < n && texto[i] == '\n') i++;
        linha[k] = '\0';
        le_linha(c, &l, linha, NULL);
    }
    return fim_leitura(c, &l);
}

int config_arg_silencioso(config *c, const char *arg)
{
    char b[160];
    snprintf(b, sizeof(b), "%s", arg);
    char *ig = strchr(b, '='), *pt = strchr(b, '.');
    if (!ig || !pt || pt > ig) return -2;
    *ig = *pt = '\0';
    return aplica(c, apara(b), apara(pt + 1), apara(ig + 1)) ? -1 : 0;
}

int config_arg(config *c, const char *arg)
{
    int r = config_arg_silencioso(c, arg);
    if (r == -2) fprintf(stderr, "argumento inválido: %s (use secao.chave=valor)\n", arg);
    else if (r) fprintf(stderr, "chave desconhecida ou valor inválido: %s\n", arg);
    return r ? -1 : 0;
}

int config_le_args(int argc, char **argv, config *c, const char **livre)
{
    if (config_le(argv[1], c)) return -1;
    *livre = NULL;
    for (int i = 2; i < argc; i++) {
        if (strchr(argv[i], '=')) {
            if (config_arg(c, argv[i])) return -1;
            printf("sobrescrito: %s\n", argv[i]);
        } else if (!*livre) {
            *livre = argv[i];
        }
    }
    return 0;
}

void config_degrau_sim(config *c)
{
    if (c->e.degrau_graus == 0) return;
    c->e.t_degrau = c->e.duracao / 2;
    c->e.theta1_degrau = c->e.theta1_ref + c->e.degrau_graus * 3.14159265358979323846 / 180;
}

void config_imprime(const config *c)
{
#define D(x) ((double)(x))   /* real pode ser float (controlador do ESP32) */
    const fisico *f = &c->f;
    const mpc_config *m = &c->mpc;
    printf("fisico: m2=%g L1=%g l2=%g I1=%g I2=%g mu1=%g mu2=%g g=%g (braço real: I1=%g mu1=%g)\n", f->m2, f->L1,
           f->l2, f->I1, f->I2, f->mu1, f->mu2, f->g, f->I1_real, f->mu1_real);
    if (m->a_max > 0 || m->tau_max > 0)
        printf("mpc: restrições no QP: |a| <= %g rad/s² (0 = sem), |torque real| <= %g N·m (0 = sem)\n", D(m->a_max),
               D(m->tau_max));
    printf("mpc: Ts=%g Np=%d Q=(%g,%g,%g,%g) Rdu=%g u=[%g,%g] du=[%g,%g] theta1=[%g,%g] dtheta<=%g qv=(%g,%g)\n",
           c->e.Ts, m->Np, D(m->Q[0]), D(m->Q[1]), D(m->Q[2]), D(m->Q[3]), D(m->Rdu), D(m->u_min), D(m->u_max),
           D(m->du_min), D(m->du_max), D(m->theta1_min), D(m->theta1_max), D(m->dtheta_max), D(m->qv_theta1),
           D(m->qv_dtheta));
    if (D(m->horizonte) > m->Np * c->e.Ts) {
        double inc = 2 * (D(m->horizonte) - m->Np * c->e.Ts) / ((double)m->Np * (m->Np - 1));
        printf("passo variável: horizonte %g s em %d estágios, h = %g ms + k·%.3g ms (último %.1f ms)\n", D(m->horizonte),
               m->Np, c->e.Ts * 1e3, inc * 1e3, (c->e.Ts + (m->Np - 1) * inc) * 1e3);
    }
    printf("     solver=%s acados_tol=%g acados_lm=%g discretizacao=%s\n", m->solver == MPC_ACADOS ? "acados" : "chronos",
           D(m->acados_tol), D(m->acados_lm), modelo_disc_nome(m->discretizacao));
    printf("     peso_exp=%g (estados %g,%g,%g,%g) rho_avg=%d terminal_dlqr=%d l_max=%d eps_rho=%g max_iter=%d t=%g\n",
           D(m->peso_exp), D(m->peso_exp_estados[0]), D(m->peso_exp_estados[1]), D(m->peso_exp_estados[2]),
           D(m->peso_exp_estados[3]), m->rho_avg, m->terminal_dlqr, m->l_max, D(m->eps_rho), m->op.max_iter, D(m->op.t));
#undef D
}

int config_pares(const char *arquivo, int argc, char **argv, const char *secoes,
                 int (*cb)(const char *par, void *ctx), void *ctx)
{
    FILE *fp = fopen(arquivo, "r");
    if (!fp) return -1;
    char linha[256], sec[32] = "", par[200];
    int r = 0;
    while (!r && fgets(linha, sizeof(linha), fp)) {
        char *p = strpbrk(linha, ";#");
        if (p) *p = '\0';
        p = apara(linha);
        if (!*p) continue;
        if (*p == '[') {
            char *f = strchr(p, ']');
            if (f) *f = '\0';
            snprintf(sec, sizeof(sec), "%s", apara(p + 1));
            continue;
        }
        char *ig = strchr(p, '=');
        if (!ig || !*sec || !strstr(secoes, sec)) continue;
        *ig = '\0';
        snprintf(par, sizeof(par), "%s.%s=%s", sec, apara(p), apara(ig + 1));
        r = cb(par, ctx);
    }
    fclose(fp);
    for (int i = 2; !r && i < argc; i++) {
        char *pt = strchr(argv[i], '.');
        if (!strchr(argv[i], '=') || !pt) continue;
        snprintf(sec, sizeof(sec), "%.*s", (int)(pt - argv[i]) < 31 ? (int)(pt - argv[i]) : 31, argv[i]);
        if (strstr(secoes, sec)) r = cb(argv[i], ctx);
    }
    return r;
}
