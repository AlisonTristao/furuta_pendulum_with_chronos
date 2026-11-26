/* Excitação em malha aberta e regressão robusta do pêndulo (excita.h). Tudo em double, menos excita_v (float: a
 * malha de 1 kHz do ESP32 chama a cada ms). Memória estática: um ensaio por vez. */
#include "excita.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#define PI 3.14159265358979323846
#define SG_M 6               /* Savitzky-Golay: janela de 2M+1 = 13 amostras (120 ms), polinômio de grau 4 */
#define HUBER_K 1.345
#define IRLS_ITER 8
#define SINAL_EPS 0.05       /* sinal(dθ2) suavizado: tanh(dθ2 / eps) [rad/s] */
#define ZETA_PROJ 0.1        /* amortecimento usado no projeto (o real tem atrito seco: não deixa chegar ao pico) */
#define DT_PROJ 0.001        /* simulação do projeto [s] */

/* ------------------------------------------------------------------------------------------- sinal */

static float env(const excita_sinal *s, float t)
{
    if (t <= 0 || t >= s->T) return 0;
    float r = s->rampa;
    if (t < r) return 0.5f - 0.5f * cosf((float)PI * t / r);
    if (t > s->T - r) return 0.5f - 0.5f * cosf((float)PI * (s->T - t) / r);
    return 1;
}

float excita_v(const excita_sinal *s, float t)
{
    float e = env(s, t);
    if (e == 0) return 0;
    float v = 0;
    for (int k = 0; k < s->n; k++) v += s->B[k] * sinf(s->w[k] * t + s->p[k]);
    return e * v;
}

static unsigned xorshift(unsigned *x)
{
    *x ^= *x << 13, *x ^= *x >> 17, *x ^= *x << 5;
    return *x;
}

/* Simula o projeto: picos de v, θ̈1, θ1 e do pêndulo linear. */
static void simula(const excita_sinal *s, double wn, double k, excita_previsao *p)
{
    double x = 0, phi = 0, dphi = 0, vant = 0;
    p->phi_pico = p->x_pico = p->v_pico = p->a_pico = 0;
    int n = (int)ceil((double)s->T / DT_PROJ);
    for (int i = 1; i <= n; i++) {
        double v = excita_v(s, (float)(i * DT_PROJ)), a = (v - vant) / DT_PROJ;
        vant = v;
        x += v * DT_PROJ;
        dphi += DT_PROJ * (-wn * wn * phi - 2 * ZETA_PROJ * wn * dphi - k * a);   /* Euler semi-implícito */
        phi += DT_PROJ * dphi;
        p->x_pico = fmax(p->x_pico, fabs(x));
        p->v_pico = fmax(p->v_pico, fabs(v));
        p->a_pico = fmax(p->a_pico, fabs(a));
        p->phi_pico = fmax(p->phi_pico, fabs(phi));
    }
    p->x_fim = x;
}

const char *excita_projeta(excita_sinal *s, const excita_params *pp, double wn, double k, double curso,
                           double a_lim, double v_lim, unsigned semente, excita_previsao *prev)
{
    if (!(pp->duracao >= 4 && pp->duracao <= EXC_NMAX * EXC_TS - 1)) return "excita.duracao fora de 4..19 s";
    if (pp->componentes < 2 || pp->componentes > EXC_COMP_MAX) return "excita.componentes fora de 2..16";
    if (!(pp->f_min > 0 && pp->f_max > pp->f_min && pp->f_max <= 10)) return "excita.f_min/f_max inválidos";
    if (!(pp->amplitude > 0.05 && pp->amplitude <= 2)) return "excita.amplitude fora de 0,05..2 rad";
    if (!(wn > 1 && k > 0.01)) return "seção [fisico] sem L1/l2/I2/m2 válidos";
    if (!(curso > 0.05)) return "curso do braço pequeno demais";
    memset(s, 0, sizeof(*s));
    s->T = (float)pp->duracao;
    s->rampa = (float)fmin(1.0, 0.1 * pp->duracao);
    /* harmônicos de 1/T em escala log, sem repetir */
    int mmin = (int)ceil(pp->f_min * pp->duracao), mmax = (int)floor(pp->f_max * pp->duracao), ult = 0;
    if (mmin < 1) mmin = 1;
    if (mmax - mmin + 1 < pp->componentes) return "faixa de frequência estreita para tantas componentes";
    unsigned rng = semente * 2654435761u + 12345u;
    if (!rng) rng = 1;
    for (int j = 0; j < pp->componentes; j++) {
        double f = pp->componentes > 1 ? (double)j / (pp->componentes - 1) : 0;
        int m = (int)lround(mmin * pow((double)mmax / mmin, f));
        if (m <= ult) m = ult + 1;
        if (m > mmax) break;
        ult = m;
        double w = 2 * PI * m / pp->duracao;
        /* amplitude de θ̈1: pêndulo com a mesma amplitude em todas (1/|H|), mas sem passar do curso (θ1 ~ A/w²)
         * nas frequências baixas, onde o pêndulo só segue o braço */
        double H = k / hypot(wn * wn - w * w, 2 * ZETA_PROJ * wn * w);
        double A = fmin(pp->amplitude / H, curso * w * w);
        s->w[s->n] = (float)w;
        s->B[s->n] = (float)(A / w);
        s->p[s->n] = (float)(2 * PI * (xorshift(&rng) / 4294967296.0));
        s->n++;
    }
    if (s->n < 2) return "menos de 2 componentes na faixa";
    /* escala: o primeiro limite que bater (pêndulo, curso, θ̈1, dθ1) */
    excita_previsao p;
    simula(s, wn, k, &p);
    double e_phi = pp->amplitude / p.phi_pico, e_x = curso / p.x_pico, e_a = a_lim / p.a_pico, e_v = v_lim / p.v_pico;
    double e = fmin(fmin(e_phi, e_x), fmin(e_a, e_v));
    for (int j = 0; j < s->n; j++) s->B[j] *= (float)e;
    simula(s, wn, k, &p);
    p.limitou = e == e_phi ? "amplitude do pêndulo" : e == e_x ? "curso do braço" : e == e_a ? "aceleração do braço"
                                                                                           : "velocidade do braço";
    if (prev) *prev = p;
    return NULL;
}

/* ------------------------------------------------------------------------------------ álgebra pequena */

/* Resolve A x = b (n x n, simétrica positiva) por Cholesky; inv != NULL recebe A⁻¹. false se não for definida. */
static bool resolve(const double A[EXC_NP][EXC_NP], const double *b, double *x, double inv[EXC_NP][EXC_NP])
{
    const int n = EXC_NP;
    double L[EXC_NP][EXC_NP] = {{0}};
    for (int i = 0; i < n; i++)
        for (int j = 0; j <= i; j++) {
            double s = A[i][j];
            for (int k = 0; k < j; k++) s -= L[i][k] * L[j][k];
            if (i == j) {
                if (s <= 1e-12 * (fabs(A[i][i]) + 1e-300)) return false;
                L[i][i] = sqrt(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
    double y[EXC_NP];
    for (int col = -1; col < (inv ? n : 0); col++) {
        double r[EXC_NP], z[EXC_NP];
        for (int i = 0; i < n; i++) r[i] = col < 0 ? b[i] : (i == col);
        for (int i = 0; i < n; i++) {
            double s = r[i];
            for (int k = 0; k < i; k++) s -= L[i][k] * y[k];
            y[i] = s / L[i][i];
        }
        for (int i = n - 1; i >= 0; i--) {
            double s = y[i];
            for (int k = i + 1; k < n; k++) s -= L[k][i] * z[k];
            z[i] = s / L[i][i];
        }
        for (int i = 0; i < n; i++) {
            if (col < 0) x[i] = z[i];
            else inv[i][col] = z[i];
        }
    }
    return true;
}

/* k-ésimo menor (quickselect, altera v). */
static double kesimo(double *v, int n, int k)
{
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        double piv = v[(lo + hi) / 2];
        int i = lo, j = hi;
        while (i <= j) {
            while (v[i] < piv) i++;
            while (v[j] > piv) j--;
            if (i <= j) {
                double t = v[i];
                v[i] = v[j], v[j] = t;
                i++, j--;
            }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else break;
    }
    return v[k];
}

static double mediana(double *v, int n)
{
    if (n <= 0) return 0;
    double a = kesimo(v, n, n / 2);
    if (n % 2) return a;
    return 0.5 * (a + kesimo(v, n, n / 2 - 1));
}

static double mediana_f(float *v, int n)   /* idem em float (resíduos de um ensaio) */
{
    if (n <= 0) return 0;
    int lo = 0, hi = n - 1, k = n / 2;
    while (lo < hi) {
        float piv = v[(lo + hi) / 2];
        int i = lo, j = hi;
        while (i <= j) {
            while (v[i] < piv) i++;
            while (v[j] > piv) j--;
            if (i <= j) {
                float t = v[i];
                v[i] = v[j], v[j] = t;
                i++, j--;
            }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else break;
    }
    return v[k];
}

/* ------------------------------------------------------------------------------------------ regressão */

/* Savitzky-Golay de grau 4 em i = -M..M (o de grau 2 atenuava θ̈2 1-2% já na ressonância e puxava c_g para
 * baixo): coeficientes do valor, da 1a e da 2a derivada no centro, calculados uma vez. */
static double s_sg[3][2 * SG_M + 1];
static bool s_sg_ok;

static void sg_coef(void)
{
    enum { G = 5 };
    double M[G][2 * G];
    for (int a = 0; a < G; a++)
        for (int b = 0; b < G; b++) {
            double sum = 0;
            for (int i = -SG_M; i <= SG_M; i++) sum += pow(i, a + b);
            M[a][b] = sum, M[a][G + b] = a == b;
        }
    for (int c = 0; c < G; c++) {   /* Gauss-Jordan (a matriz de Gram é bem condicionada para M pequeno) */
        int piv = c;
        for (int r = c + 1; r < G; r++)
            if (fabs(M[r][c]) > fabs(M[piv][c])) piv = r;
        for (int k = 0; k < 2 * G; k++) {
            double t = M[c][k];
            M[c][k] = M[piv][k], M[piv][k] = t;
        }
        double d = M[c][c];
        for (int k = 0; k < 2 * G; k++) M[c][k] /= d;
        for (int r = 0; r < G; r++)
            if (r != c) {
                double f = M[r][c];
                for (int k = 0; k < 2 * G; k++) M[r][k] -= f * M[c][k];
            }
    }
    for (int d = 0; d < 3; d++)   /* b_d = Σ_i (G⁻¹ [1 i i² ...])_d y_i; derivada d = d!·b_d */
        for (int i = -SG_M; i <= SG_M; i++) {
            double sum = 0;
            for (int b = 0; b < G; b++) sum += M[d][G + b] * pow(i, b);
            s_sg[d][i + SG_M] = sum * (d == 2 ? 2 : 1);
        }
    s_sg_ok = true;
}

static void savgol(const float *y, int n, double ts, float *y0, float *d1, float *d2)
{
    if (!s_sg_ok) sg_coef();
    for (int k = SG_M; k < n - SG_M; k++) {
        double s0 = 0, s1 = 0, s2 = 0, yc = y[k];
        for (int i = -SG_M; i <= SG_M; i++) {
            double v = (double)y[k + i] - yc;   /* em volta do centro: sem perder precisão em float */
            s0 += s_sg[0][i + SG_M] * v, s1 += s_sg[1][i + SG_M] * v, s2 += s_sg[2][i + SG_M] * v;
        }
        if (y0) y0[k] = (float)(yc + s0);
        if (d1) d1[k] = (float)(s1 / ts);
        if (d2) d2[k] = (float)(s2 / ts / ts);
    }
}

static void linha(const excita_trabalho *tr, int k, const float *v1, double x[EXC_NP])
{
    double th = tr->th[k], s = sin(th), c = cos(th), v = v1[k];
    x[0] = s;
    x[1] = v * v * sin(2 * th);
    x[2] = -c * (double)tr->a[k];
    x[3] = -c * (double)tr->a[k - 1];
    x[4] = -tr->w[k];
    x[5] = -tanh((double)tr->w[k] / SINAL_EPS);
    x[6] = c;
}

const char *excita_regressao(const float *th2, const float *v1, int n, excita_trabalho *tr, excita_ajuste *aj)
{
    memset(aj, 0, sizeof(*aj));
    if (n > EXC_NMAX) n = EXC_NMAX;
    int k0 = SG_M + 1, k1 = n - SG_M;   /* k-1 também precisa da aceleração */
    if (k1 - k0 < 100) return "poucas amostras";
    savgol(th2, n, EXC_TS, tr->th, tr->w, tr->al);
    savgol(v1, n, EXC_TS, NULL, tr->a, NULL);   /* θ̈1 pelo mesmo filtro que θ̈2 */
    for (int k = 0; k < n; k++) aj->amp = fmax(aj->amp, fabs(fmod(fabs(th2[k]), 2 * PI) - PI));

    double c[EXC_NP] = {0}, inv[EXC_NP][EXC_NP];
    double sigma = 0;
    int m = k1 - k0;
    for (int it = 0; it <= IRLS_ITER; it++) {
        double A[EXC_NP][EXC_NP] = {{0}}, b[EXC_NP] = {0}, yy = 0, sw = 0, swy = 0;
        int baixos = 0;
        for (int k = k0; k < k1; k++) {
            double x[EXC_NP], y = tr->al[k], w = 1;
            linha(tr, k, v1, x);
            if (it > 0) {
                double r = fabs(tr->r[k - k0]);
                if (r > HUBER_K * sigma) w = HUBER_K * sigma / r, baixos++;
            }
            for (int i = 0; i < EXC_NP; i++) {
                for (int j = 0; j <= i; j++) A[i][j] += w * x[i] * x[j];
                b[i] += w * x[i] * y;
            }
            yy += w * y * y, sw += w, swy += w * y;
        }
        for (int i = 0; i < EXC_NP; i++)
            for (int j = i + 1; j < EXC_NP; j++) A[i][j] = A[j][i];
        if (!resolve(A, b, c, inv)) return "regressores colineares (o pêndulo mexeu pouco?)";
        /* resíduos e escala robusta (1,4826·MAD) */
        for (int k = k0; k < k1; k++) {
            double x[EXC_NP], r = tr->al[k];
            linha(tr, k, v1, x);
            for (int i = 0; i < EXC_NP; i++) r -= c[i] * x[i];
            tr->r[k - k0] = (float)r, tr->tmp[k - k0] = (float)fabs(r);
        }
        sigma = 1.4826 * mediana_f(tr->tmp, m);
        if (sigma <= 0) sigma = 1e-9;
        memcpy(aj->A, A, sizeof(A));
        memcpy(aj->b, b, sizeof(b));
        aj->yy = yy;
        double ssr = yy, my = swy / sw;
        for (int i = 0; i < EXC_NP; i++) ssr -= c[i] * b[i];   /* resíduo ponderado: yᵀWy − cᵀXᵀWy */
        double sst = yy - sw * my * my;
        aj->r2 = sst > 0 ? 1 - ssr / sst : 0;
        aj->frac_peso = (double)baixos / m;
    }
    memcpy(aj->c, c, sizeof(c));
    for (int i = 0; i < EXC_NP; i++) aj->ep[i] = sigma * sqrt(fmax(inv[i][i], 0));
    aj->sigma = sigma;
    aj->n = m;
    return NULL;
}

/* ---------------------------------------------------------------------------------- vários ensaios */

double excita_ca(const double c[EXC_NP]) { return c[2] + c[3]; }

double excita_atraso_ms(const double c[EXC_NP])
{
    double s = c[2] + c[3];
    return s != 0 ? 1e3 * EXC_TS * c[3] / s : 0;
}

/* Coeficientes que decidem quem destoa: c_g e c_a (soma), os bem determinados. O atrito (c_v, c_s) troca de
 * um para o outro entre ensaios sem que o ensaio esteja ruim. */
static double chave(const excita_ajuste *a, int q)
{
    return q == 0 ? a->c[0] : excita_ca(a->c);
}

const char *excita_combina(const excita_ajuste *aj, int n, excita_final *f)
{
    memset(f, 0, sizeof(*f));
    if (n < 1 || n > EXC_ENSAIOS_MAX) return "número de ensaios inválido";
    f->total = n;
    double v[EXC_ENSAIOS_MAX];
    for (int i = 0; i < EXC_NP; i++) {
        for (int j = 0; j < n; j++) v[j] = aj[j].c[i];
        f->med[i] = mediana(v, n);
        for (int j = 0; j < n; j++) v[j] = fabs(aj[j].c[i] - f->med[i]);
        f->disp[i] = 1.4826 * mediana(v, n);
    }
    for (int j = 0; j < n; j++) f->aceito[j] = 1;
    if (n >= 3) {
        for (int q = 0; q < 2; q++) {
            double med, d;
            for (int j = 0; j < n; j++) v[j] = chave(&aj[j], q);
            med = mediana(v, n);
            for (int j = 0; j < n; j++) v[j] = fabs(chave(&aj[j], q) - med);
            /* piso: 1% do valor (com ensaios quase iguais o MAD ~ 0 descartaria tudo) */
            d = fmax(1.4826 * mediana(v, n), 0.01 * fabs(med));
            for (int j = 0; j < n; j++)
                if (fabs(chave(&aj[j], q) - med) > 3 * d) f->aceito[j] = 0;
        }
    }
    double A[EXC_NP][EXC_NP] = {{0}}, b[EXC_NP] = {0}, yy = 0;
    int m = 0;
    double sigma2 = 0;
    for (int j = 0; j < n; j++) {
        if (!f->aceito[j]) continue;
        for (int r = 0; r < EXC_NP; r++) {
            for (int s = 0; s < EXC_NP; s++) A[r][s] += aj[j].A[r][s];
            b[r] += aj[j].b[r];
        }
        yy += aj[j].yy;
        sigma2 += aj[j].sigma * aj[j].sigma;
        m++;
    }
    if (!m) return "nenhum ensaio aceito";
    f->aceitos = m;
    double inv[EXC_NP][EXC_NP];
    if (!resolve(A, b, f->c, inv)) return "equações normais singulares";
    double sigma = sqrt(sigma2 / m);
    for (int i = 0; i < EXC_NP; i++) f->ep[i] = sigma * sqrt(fmax(inv[i][i], 0));
    double r2 = 0;
    for (int j = 0; j < n; j++) r2 += f->aceito[j] ? aj[j].r2 : 0;
    f->r2 = r2 / m;
    return NULL;
}

const char *excita_para_fisico(const double c[EXC_NP], double m2, double g, double l2_fixo, excita_fisico *f)
{
    memset(f, 0, sizeof(*f));
    double cg = c[0], cc = c[1], ca = excita_ca(c);
    if (!(cg > 1)) return "c_g <= 0: o pêndulo não oscilou como pêndulo";
    if (!(ca > 0)) return "c_a <= 0: o braço não acoplou no pêndulo (sinal do encoder ou do motor?)";
    f->l2_da_regressao = !(l2_fixo > 0);
    f->l2 = f->l2_da_regressao ? 2 * cc * g / cg : l2_fixo;
    if (!(f->l2 > 0.01 && f->l2 < 0.5)) return "l2 fora de 1..50 cm";
    f->J = g * f->l2 / cg;
    f->L1 = ca * g / cg;
    f->I2 = m2 * (f->J - f->l2 * f->l2);
    f->mu2 = m2 * c[4] * f->J;
    f->Tc = m2 * c[5] * f->J;
    f->zero = c[6] / cg;
    f->periodo = 2 * PI / sqrt(cg);
    if (!(f->I2 > 0)) return "I2 <= 0 (l2 grande demais para o período medido)";
    return NULL;
}
