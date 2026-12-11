/* Modelo do pêndulo de Furuta (artigo ICIT 27, seção IV): dinâmica não linear, 8 ρ e qLPV discreto por ZOH.
 * Estado x = (θ1, θ2, dθ1, dθ2), θ2 = 0 no topo; entrada u = torque no braço [N·m]. Matrizes em ordem de coluna. */
#ifndef MODELO_H
#define MODELO_H

#include "real.h"

/* Parâmetros físicos (SI). */
typedef struct {
    double m2, L1, l2, I1, I2, mu1, mu2, g;
    double I1_real, mu1_real;   /* braço REAL (motor + braço + eixo do pêndulo, sem m2): só para o torque do motor */
} fisico;

/* Parâmetros agrupados (eq. 9) + Ts e o limite de velocidade usado em f_ρ.
 * β = I2 + m2 l2² (= δ), não m2 l2²: com o pêndulo inclinado θ2, a haste soma (I2 + m2 l2²) sin²θ2 à inércia do
 * braço (a inércia dela em torno do próprio eixo é ~0). Corrigido em 11/12/2026; antes β = m2 l2² (35 % menor). */
typedef struct {
    double alpha, beta, gamma, delta, eta, mu1, mu2, Ts, vmax;
    double alpha_r, mu1_r;   /* braço real: alpha_r = I1_real + m2 L1² (torque que o motor de passo faz) */
    double tc2;   /* atrito seco no pêndulo [N·m] (só na planta simulada; o MPC usa 0) */
    int disc;     /* discretização de modelo_zoh/_h: MODELO_ZOH (0), MODELO_RK4, MODELO_EULER */
} modelo;

/* Discretização do qLPV por estágio, x+ = A x + B u com u constante no estágio (M = h·[Ac Bc; 0 0]):
 * ZOH = expm(M) (exata para o modelo congelado); RK4 = Taylor de ordem 4 de expm(M), que é o passo de RK4 de um
 * sistema linear (3 produtos 5×5 contra ~7 + escalonamentos); Euler = I + M (sem produto, instável para passos
 * grandes nos modos oscilantes). */
enum { MODELO_ZOH = 0, MODELO_EULER = 1, MODELO_RK4 = 4 };
const char *modelo_disc_nome(int disc);

modelo modelo_de_fisico(fisico f, double Ts, double vmax);

/* ẋ = f(x, u) (eq. 9). */
void modelo_ode(const modelo *m, const double x[4], double u, double dx[4]);
/* θ̈1 que o torque u produz no estado x: o que o motor de passo impõe ao braço. */
double modelo_acel_braco(const modelo *m, const double x[4], double u);
/* Planta: RK4 com nsub subpassos em Ts, u constante. */
void modelo_passo(const modelo *m, double x[4], double u, int nsub);
/* Planta como no hardware: o motor impõe θ̈1 = a (constante) e o pêndulo responde. RK4 com nsub subpassos em h. */
void modelo_passo_acel(const modelo *m, double x[4], double a, double h, int nsub);
/* Idem para o controlador (estimador, compensação do atraso): contas no tipo real (float no ESP32), sem atrito seco. */
void modelo_passo_acel_ctl(const modelo *m, double x[4], double a, double h, int nsub);

/* ρ e ZOH no tipo do controlador (real.h); o resto em double (planta simulada, estimador, compensação de atraso).
 * ρ = f_ρ(x) (8, eq. 12), na escala de Ts (ρ·Ts), com dθ saturadas em ±vmax. */
void modelo_rho(const modelo *m, const real x[4], real r[8]);
/* Saídas restringidas no MPC, lineares em (x, u) com os ρ do estado x (forma qLPV, dθ saturadas como em f_ρ):
 *   a   = θ̈1 imposta ao braço   = Ca·x + Da·u   (1ª linha do modelo com o braço virtual: é o que o firmware manda)
 *   τ   = torque do motor        = Ct·x + Dt·u   (1ª linha do modelo com o braço REAL, alpha_r e mu1_r, com essa a)
 * τ = κ a + φ1 θ2 + φ3 θ̇1 + φ4 θ̇2, com κ = (alpha_r + β sin²θ2) − γ² cos²θ2 / δ (θ̈2 tirado da 2ª linha). */
void modelo_saidas(const modelo *m, const real x[4], real Ca[4], real *Da, real Ct[4], real *Dt);

/* (A, B) de um estágio por ZOH (eq. 13): A 4×4 (coluna), B 4. r na escala de Ts. */
void modelo_zoh(const modelo *m, const real r[8], real A[16], real B[4]);
/* Idem com passo h (r continua na escala de Ts): estágios de duração diferente no horizonte. */
void modelo_zoh_h(const modelo *m, const real r[8], real h, real A[16], real B[4]);

#endif
