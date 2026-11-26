/* Identificação do pêndulo por excitação em malha aberta: furuta -excita <n> (excitacao.h).
 *
 * Com o pêndulo pendurado (o -excita faz o homing antes se a malha não estiver em READY): o braço vai ao meio e, n vezes, segue um multisseno de velocidade
 * projetado com o modelo em uso (comum/excita.c: componentes de excita.f_min a f_max Hz, fases sorteadas por
 * ensaio, escala pelo primeiro limite entre o pêndulo em excita.amplitude, o braço em excita.curso, θ̈1 em A_LIM e
 * dθ1 em V_LIM). A malha de 1 kHz gera o sinal e grava θ2 e a velocidade comandada a cada 10 ms (sem o atraso de
 * uma tarefa); cada ensaio é uma regressão robusta, e os que destoam em c_g ou c_a são descartados antes de somar.
 *
 * O pêndulo não precisa estar parado no início (a regressão é da equação, não de uma resposta a partir do
 * repouso): os ensaios seguem um atrás do outro, com o braço voltando ao meio entre eles.
 *
 * l2: o termo centrífugo (c_c) é o menos excitado com o pêndulo embaixo. Se ele varia pouco entre os ensaios
 * (< L2_DISP), l2 = 2 c_c g / c_g; senão fica o l2 em uso (só c_c depende dele: c_g, c_a e c_v ficam exatos). */
#include "excitacao.h"

#include "controle.h"
#include "embarcado.h"
#include "excita.h"
#include "operacao.h"
#include "saida.h"

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define A_LIM 150.0f    /* pico de θ̈1 [rad/s²]: a metade do A_MAX (o motor perdia passos com 250) */
#define V_LIM 15.0f     /* pico de dθ1 [rad/s] (V_MAX 25) */
#define MARGEM 0.15f    /* do limite de software [rad] */
#define L2_DISP 0.15    /* dispersão relativa máxima de c_c entre ensaios para usar o l2 da regressão */
#define DEC_MS 10       /* gravação a cada 10 ms (EXC_TS) */

typedef struct {
    float t2[EXC_NMAX], v[EXC_NMAX];
    excita_trabalho tr;
    excita_ajuste aj[EXC_ENSAIOS_MAX];
} memoria;

static memoria *s_mem;          /* PSRAM, alocada no primeiro -excita */
static excita_sinal s_sinal;    /* lido pela malha durante o movimento */
static bool s_tem;              /* resultado válido do último -excita */
static double s_fis[4];         /* L1, l2, I2, mu2 identificados */

static const char *espera_mov(double max_s)
{
    for (int i = 0; controle_movendo(); i++) {
        if (operacao_abortada()) return "interrompido (-stop)";
        if (i * 0.01 > max_s) return "o movimento do braço não acabou a tempo";
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (controle_estado() != EST_PRONTO) return controle_erro()[0] ? controle_erro() : "a malha saiu de READY";
    return NULL;
}

static const char *vai(float alvo)
{
    if (!controle_vai(alvo)) return "a malha não aceitou o movimento (não está em READY)";
    return espera_mov(20);
}

static double rel(double d, double v) { return v != 0 ? fabs(d / v) : 1e9; }

const char *excitacao_roda(int n)
{
    if (embarcado_ativo()) return "tem um ensaio rodando";
    if (controle_estado() != EST_PRONTO) return "a malha não está em READY depois do homing";
    if (n < 1 || n > EXC_ENSAIOS_MAX) return "n entre 1 e 20";
    if (!s_mem) s_mem = heap_caps_malloc(sizeof(memoria), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_mem) return "sem memória (PSRAM) para a gravação";
    memoria *M = s_mem;
    s_tem = false;

    excita_cfg ec;
    embarcado_excita_cfg(&ec);
    double f0[4], m2, g;
    embarcado_fisico(f0, &m2, &g);
    double J = f0[2] / m2 + f0[1] * f0[1], wn = sqrt(g * f0[1] / J), k = f0[0] * f0[1] / J;
    double curso = fmin(ec.curso, (double)(controle_limite() - MARGEM));
    excita_params pp = {ec.duracao, ec.amplitude, ec.f_min, ec.f_max, ec.componentes};
    int esperadas = (int)(ec.duracao / EXC_TS) - 2;

    const char *e = vai(0.0f);
    if (e) return e;
    saida_aviso("excita: %d ensaios de %.0f s, %d componentes de %.2f a %.2f Hz, pêndulo até %.2f rad, braço até "
                "±%.2f rad (modelo em uso: período %.3f s, k %.3f). Não encoste no pêndulo; -stop interrompe",
                n, ec.duracao, ec.componentes, ec.f_min, ec.f_max, ec.amplitude, curso, 2 * M_PI / wn, k);
    saida_printf("ens. | limitou              | φ prev/real | R²     σ     outl. | c_g    c_c    c_a    atraso c_v    c_s\n");
    int m = 0;
    for (int j = 0; j < n; j++) {
        excita_previsao pv;
        if ((e = excita_projeta(&s_sinal, &pp, wn, k, curso, A_LIM, V_LIM, (unsigned)j + 1, &pv))) return e;
        if (!controle_excita_sinal(&s_sinal, M->t2, M->v, EXC_NMAX, DEC_MS))
            return "a malha não aceitou a excitação (não está em READY)";
        if ((e = espera_mov(ec.duracao + 5))) return e;
        int na = controle_gravadas();
        const char *volta = vai(0.0f);                 // a deriva do multisseno: de volta ao meio
        if (na < esperadas) {
            saida_aviso("  ensaio %d: só %d de %d amostras (o braço parou no limite?): descartado", j + 1, na,
                        esperadas);
            if (volta) return volta;
            continue;
        }
        excita_ajuste *aj = &M->aj[m];
        if ((e = excita_regressao(M->t2, M->v, na, &M->tr, aj))) {
            saida_aviso("  ensaio %d: %s: descartado", j + 1, e);
            if (volta) return volta;
            continue;
        }
        const double *c = aj->c;
        saida_printf("%4d | %-20s | %.2f / %.2f | %.4f %5.2f %4.1f%% | %6.2f %6.3f %6.3f %5.1f %6.3f %6.2f\n",
                     j + 1, pv.limitou, pv.phi_pico, aj->amp, aj->r2, aj->sigma, 100 * aj->frac_peso, c[0], c[1],
                     excita_ca(c), excita_atraso_ms(c), c[4], c[5]);
        m++;
        if (volta) return volta;
    }
    if (m < 1) return "nenhum ensaio aproveitável";

    excita_final fin;
    if ((e = excita_combina(M->aj, m, &fin))) return e;
    const double *c = fin.c;
    saida_aviso("excita: %d de %d ensaios aceitos (os que destoam em c_g ou c_a saem), R² %.4f", fin.aceitos, m,
                fin.r2);
    saida_printf("combinado (± dispersão entre ensaios): c_g %.3f ± %.3f | c_c %.4f ± %.4f | c_a %.4f ± %.4f | "
                 "c_v %.3f ± %.3f | c_s %.3f ± %.3f | atraso de θ̈1 %.1f ms\n",
                 c[0], fin.disp[0], c[1], fin.disp[1], excita_ca(c), hypot(fin.disp[2], fin.disp[3]), c[4],
                 fin.disp[4], c[5], fin.disp[5], excita_atraso_ms(c));

    bool l2_reg = m >= 2 && rel(fin.disp[1], c[1]) < L2_DISP;
    excita_fisico fr;
    e = excita_para_fisico(c, m2, g, l2_reg ? -1 : f0[1], &fr);
    if (e && l2_reg) {                                  // l2 da regressão inviável: tenta com o em uso
        l2_reg = false;
        e = excita_para_fisico(c, m2, g, f0[1], &fr);
    }
    if (e) return e;
    saida_printf("período %.4f s (modelo em uso %.4f s); zero do θ2 %+.4f rad (%+.2f°, só informativo: o -calibra "
                 "corrige); atrito seco Tc ≈ %.2e N·m (sim.tc2); o atrito se divide entre c_v e c_s (os dois juntos "
                 "são o que vale)\n",
                 fr.periodo, 2 * M_PI / wn, fr.zero, fr.zero * 180 / M_PI, fr.Tc);
    saida_printf("[fisico] identificado (m2 = %.5f fixo; l2 %s):\n  L1  = %.5f   (em uso %.5f, %+.1f%%)\n"
                 "  l2  = %.5f   (em uso %.5f, %+.1f%%)\n  I2  = %.4e (em uso %.4e, %+.1f%%)\n"
                 "  mu2 = %.4e (em uso %.4e, %+.1f%%)\n",
                 m2, l2_reg ? "da regressão" : "mantido: c_c variou muito entre os ensaios", fr.L1, f0[0],
                 100 * (fr.L1 / f0[0] - 1), fr.l2, f0[1], 100 * (fr.l2 / f0[1] - 1), fr.I2, f0[2],
                 100 * (fr.I2 / f0[2] - 1), fr.mu2, f0[3], 100 * (fr.mu2 / f0[3] - 1));
    s_fis[0] = fr.L1, s_fis[1] = fr.l2, s_fis[2] = fr.I2, s_fis[3] = fr.mu2;
    s_tem = true;
    saida_aviso("excita: usar -> furuta -excita_usa (até o reset) ou furuta -excita_grava (também na flash). "
                "O motor esquentou: espere esfriar antes do start");
    return NULL;
}

const char *excitacao_usa(bool grava)
{
    if (!s_tem) return "nenhum -excita com resultado nesta sessão";
    if (embarcado_ativo() || operacao_ocupada()) return "tem um ensaio ou operação rodando";
    if (!embarcado_fisico_define(s_fis, grava)) return "não deu para mudar a configuração";
    saida_aviso("[fisico] do -excita em uso%s: L1 %.5f, l2 %.5f, I2 %.4e, mu2 %.4e (ini -show mostra; vale no "
                "próximo start)",
                grava ? " e gravado na flash (vale no boot; -excita_esquece volta ao furuta.ini)" : " até o reset",
                s_fis[0], s_fis[1], s_fis[2], s_fis[3]);
    return NULL;
}
