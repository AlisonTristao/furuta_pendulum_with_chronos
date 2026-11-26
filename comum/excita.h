/* Identificação do pêndulo por excitação em malha aberta (furuta -excita no firmware; pc/excita_sim.exe no PC).
 *
 * Pêndulo pendurado, braço seguindo um multisseno de velocidade (excita_sinal): o pêndulo responde em várias
 * frequências em volta da ressonância e a equação dele, dividida por J = I2/m2 + l2², é linear nos coeficientes
 *
 *   θ̈2 = c_g sin θ2 + c_c dθ1² sin 2θ2 − c_a cos θ2 θ̈1 − c_v dθ2 − c_s sinal(dθ2) + c_o cos θ2
 *
 *   c_g = g l2/J,  c_c = l2²/(2J),  c_a = L1 l2/J,  c_v = μ2/(m2 J),  c_s = Tc/(m2 J),  c_o = c_g·δ (θ2 verdadeiro =
 *   medido + δ: sin(θ2 + δ) ≈ sin θ2 + δ cos θ2)
 *
 * Por ensaio: mínimos quadrados robustos (Huber, IRLS) com θ̈2, dθ2 e θ̈1 por Savitzky-Golay (o mesmo filtro nos
 * dois lados da equação); θ̈1 entra com atraso 0 e 1 amostra (a soma é c_a, a razão dá o atraso do motor).
 * Vários ensaios (fases sorteadas diferentes em cada um): mediana e MAD por coeficiente descartam o ensaio que
 * destoa, e os aceitos são somados nas equações normais (excita_combina). */
#ifndef EXCITA_H
#define EXCITA_H

#ifdef __cplusplus
extern "C" {
#endif

#define EXC_COMP_MAX 16      /* componentes do multisseno */
#define EXC_NMAX 2048        /* amostras por ensaio (duracao / EXC_TS) */
#define EXC_TS 0.01          /* amostragem da gravação [s] */
#define EXC_NP 7             /* c_g, c_c, c_a0, c_a1, c_v, c_s, c_o */
#define EXC_ENSAIOS_MAX 20

/* Velocidade do braço v(t) = env(t)·Σ B_k sin(w_k t + p_k): começa e termina parado (env sobe e desce em `rampa`
 * segundos, cosseno levantado). Em float: avaliado a cada ms pela malha de 1 kHz do ESP32. */
typedef struct {
    int n;
    float w[EXC_COMP_MAX], B[EXC_COMP_MAX], p[EXC_COMP_MAX];   /* [rad/s], [rad/s], [rad] */
    float T, rampa;                                            /* [s] */
} excita_sinal;

typedef struct {
    double duracao;      /* [s] por ensaio */
    double amplitude;    /* pico do pêndulo previsto pelo modelo linear [rad] */
    double f_min, f_max; /* faixa do multisseno [Hz] */
    int componentes;
} excita_params;

/* O que o projeto prevê com o modelo linear do pêndulo pendurado (φ̈ = −ωn² φ − 2ζωn φ̇ − k θ̈1). */
typedef struct {
    double phi_pico, x_pico, x_fim, v_pico, a_pico;   /* [rad], [rad], [rad], [rad/s], [rad/s²] */
    const char *limitou;                              /* qual limite definiu a escala */
} excita_previsao;

/* Projeta o sinal (fases sorteadas pela semente; frequências múltiplas de 1/duracao entre f_min e f_max, em
 * escala log). wn, k: pêndulo do modelo em uso; curso: |θ1| máximo [rad]; a_lim, v_lim: picos do braço. NULL se
 * deu certo, ou o motivo. */
const char *excita_projeta(excita_sinal *s, const excita_params *pp, double wn, double k, double curso,
                           double a_lim, double v_lim, unsigned semente, excita_previsao *prev);
float excita_v(const excita_sinal *s, float t);   /* velocidade do braço [rad/s] em t; 0 fora de [0, T] */

typedef struct {
    double c[EXC_NP];        /* coeficientes (ordem do cabeçalho) */
    double ep[EXC_NP];       /* erro padrão de cada um */
    double A[EXC_NP][EXC_NP], b[EXC_NP], yy;   /* equações normais com os pesos de Huber (para somar ensaios) */
    double r2;               /* R² (ponderado) */
    double sigma;            /* escala robusta do resíduo [rad/s²] */
    double frac_peso;        /* fração das amostras com peso < 1 (outliers amortecidos) */
    int n;                   /* amostras usadas */
    double amp;              /* maior |θ2 − π| gravado [rad] */
} excita_ajuste;

/* Área de trabalho de um ensaio (~48 kB: no ESP32, na PSRAM). */
typedef struct {
    float th[EXC_NMAX], w[EXC_NMAX], al[EXC_NMAX], a[EXC_NMAX], r[EXC_NMAX], tmp[EXC_NMAX];
} excita_trabalho;

/* Um ensaio: th2 (θ2 contínuo, 0 = topo) e v1 (velocidade comandada do braço) a cada EXC_TS. NULL se deu certo. */
const char *excita_regressao(const float *th2, const float *v1, int n, excita_trabalho *tr, excita_ajuste *aj);

typedef struct {
    double c[EXC_NP], ep[EXC_NP];   /* combinado (equações normais dos ensaios aceitos) */
    double med[EXC_NP], disp[EXC_NP];   /* mediana e dispersão robusta (1,4826·MAD) entre os ensaios */
    double r2;
    int aceitos, total;
    unsigned char aceito[EXC_ENSAIOS_MAX];
} excita_final;

/* Combina n ensaios. NULL se deu certo (pelo menos um aceito). */
const char *excita_combina(const excita_ajuste *aj, int n, excita_final *f);

/* Derivados dos coeficientes. */
double excita_ca(const double c[EXC_NP]);         /* c_a0 + c_a1 */
double excita_atraso_ms(const double c[EXC_NP]);  /* atraso efetivo de θ̈1 [ms] */

/* Parâmetros físicos para a seção [fisico], com m2 fixo (só escala I2 e μ2). l2_fixo > 0: usa esse l2 (só o termo
 * centrífugo c_c depende dele; c_g, c_a e c_v ficam exatos); <= 0: o da regressão (2 c_c g / c_g). */
typedef struct {
    double L1, l2, I2, mu2;  /* [m], [m], [kg m²], [N m s] */
    double J;                /* J/m2 [m²] */
    double Tc;               /* atrito seco [N m] (para sim.tc2) */
    double zero;             /* θ2 verdadeiro − medido [rad] (c_o / c_g): só informativo */
    double periodo;          /* 2π/√c_g [s] */
    int l2_da_regressao;
} excita_fisico;

/* NULL se deu certo, ou o motivo (ex.: I2 < 0). */
const char *excita_para_fisico(const double c[EXC_NP], double m2, double g, double l2_fixo, excita_fisico *f);

#ifdef __cplusplus
}
#endif

#endif
