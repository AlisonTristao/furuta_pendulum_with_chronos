/* Operações longas numa tarefa própria: máquina de estados (operacao.h).
 *
 * O comando do terminal só grava o pedido e acorda a tarefa; ela anda de estado em estado a cada TICK_MS até voltar a
 * OP_LIVRE. Os estados que esperam a malha (parar, homing, ensaio) são consultados a cada tick; os que já são uma
 * rotina inteira (inclina_roda, ident_roda, ident_calibra, excitacao_roda) rodam de uma vez e olham operacao_abortada() nos laços.
 *
 *   home     HOMING
 *   auto     ESPERA_PARAR -> HOMING -> ZERO (se inclinacao.pontos > 0) -> PARTIDA
 *   lote     ESPERA_PARAR -> HOMING -> ZERO -> [PARTIDA -> ENSAIO -> HOMING]* n
 *   inclina  INCLINA          calibra  CALIBRA          ident  IDENT
 *   excita   [HOMING ->] EXCITA (o homing só se a malha não estiver em READY: o driver desliga 10 s parado)
 *
 * O -auto termina no PARTIDA: o ensaio segue no embarcado.c (núcleo 1), parado pelo -stop como sempre. O lote espera
 * cada ensaio (ENSAIO) e só parte com o pêndulo parado embaixo (a condição de partida do próprio ensaio).
 *
 * -stop (operacao_aborta) em qualquer estado: o próximo tick desliga o ensaio, desliga o driver se o braço se mexia
 * (homing, varredura) e volta a LIVRE; no lote, restaura ensaio.lado e ensaio.duracao. */
#include "operacao.h"

#include "controle.h"
#include "embarcado.h"
#include "excitacao.h"
#include "ident.h"
#include "inclina.h"
#include "saida.h"
#include "stepper.h"

#include <math.h>
#include <stdio.h>

#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PI 3.14159265358979323846
#define TICK_MS 20
#define PARADO_MS 1000        /* ESPERA_PARAR: θ2 variando menos de PARADO_RAD por este tempo */
#define PARADO_RAD 0.01f
#define ESPERA_MAX_MS 20000   /* ...ou desiste de esperar (zera mesmo assim, avisando) */
#define PARTIDA_MS 1000       /* ENSAIO: tempo para o embarcado ficar ativo depois do liga */
#define LOTE_MAX 40

static TaskHandle_t s_tarefa;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile op_estado s_estado = OP_LIVRE;
static volatile bool s_ocupada, s_aborta;
static op_pedido s_ped;
static double s_arg;
static int s_dur;

/* Estado de cada etapa (só a tarefa mexe). */
static int s_ms;                       /* tempo no estado atual */
static float s_th_min, s_th_max;       /* ESPERA_PARAR */
static int s_quieto_ms;

/* Lote */
static int s_rodada, s_n;
static int s_lado0;
static double s_dur0;
static int s_feitas[2], s_limpas[2], s_quedas[2], s_subiram[2];
static double s_soma_topo[2];

const char *operacao_pedido_nome(op_pedido p)
{
    switch (p) {
        case PED_HOME: return "home";
        case PED_AUTO: return "auto";
        case PED_INCLINA: return "inclina";
        case PED_CALIBRA: return "calibra";
        case PED_IDENT: return "ident";
        case PED_LOTE: return "lote";
        case PED_EXCITA: return "excita";
    }
    return "?";
}

static const char *nome_estado(op_estado e)
{
    switch (e) {
        case OP_LIVRE: return "livre";
        case OP_ESPERA_PARAR: return "esperando o pêndulo parar";
        case OP_HOMING: return "homing";
        case OP_ZERO: return "zero pela oscilação";
        case OP_INCLINA: return "varredura da mesa";
        case OP_CALIBRA: return "oscilação livre (zero)";
        case OP_IDENT: return "oscilação livre (ident)";
        case OP_EXCITA: return "excitação (identificação)";
        case OP_PARTIDA: return "partida";
        case OP_ENSAIO: return "ensaio";
    }
    return "?";
}

const char *operacao_nome(void)
{
    static char buf[64];
    op_estado e = s_estado;
    if (e == OP_LIVRE) return "livre";
    if (s_ped == PED_LOTE)
        snprintf(buf, sizeof(buf), "lote %d/%d: %s", s_rodada + 1, s_n, nome_estado(e));
    else
        snprintf(buf, sizeof(buf), "%s: %s", operacao_pedido_nome(s_ped), nome_estado(e));
    return buf;
}

bool operacao_ocupada(void) { return s_ocupada; }
op_estado operacao_estado(void) { return s_estado; }
bool operacao_abortada(void) { return s_aborta; }

void operacao_aborta(void)
{
    if (s_ocupada) s_aborta = true;
}

const char *operacao_pede(op_pedido p, double arg, int dur)
{
    if (p == PED_IDENT && !(arg > 0.01 && arg < 1)) return "informe o l2 medido em metros (ex.: furuta -ident 0.085)";
    if (p == PED_LOTE && (arg < 1 || arg > LOTE_MAX)) return "n entre 1 e 40";
    if (p == PED_LOTE && (dur < 5 || dur > 60)) return "duração entre 5 e 60 s";
    if (p == PED_EXCITA && (arg < 1 || arg > 20)) return "n entre 1 e 20 (ex.: furuta -excita 5)";
    if (embarcado_ativo()) return "tem um ensaio rodando (furuta -stop)";
    bool aceito = false;
    taskENTER_CRITICAL(&s_mux);
    if (!s_ocupada) {
        s_ocupada = true, s_aborta = false;
        s_ped = p, s_arg = arg, s_dur = dur;
        aceito = true;
    }
    taskEXIT_CRITICAL(&s_mux);
    if (!aceito) return "tem uma operação rodando (furuta -stop interrompe)";
    xTaskNotifyGive(s_tarefa);
    return NULL;
}

/* ---------------------------------------------------------------- transições */

static void entra(op_estado e)
{
    s_estado = e;
    s_ms = 0;
    if (e == OP_ESPERA_PARAR) s_quieto_ms = 0;
}

/* Depois do homing (e do ZERO, que vem dele) no -auto e na 1ª rodada do lote. */
static op_estado depois_do_homing(void)
{
    inclinacao_params ip;
    embarcado_inclinacao_params(&ip);
    if (s_ped == PED_LOTE && s_rodada > 0) return OP_PARTIDA;   // rodadas seguintes: só o homing
    return ip.pontos > 0 ? OP_ZERO : OP_PARTIDA;
}

static void curso(void)
{
    saida_aviso("pronto: meio curso %.4f rad, limite de software ±%.4f rad", (double)controle_meio_curso(),
                (double)controle_limite());
}

/* ESPERA_PARAR: uma leitura só não basta (logo depois de um -stop o pêndulo ainda balança); pela posição e não pelo
 * dθ2, que parado na divisa entre duas contagens do encoder dá picos de ~0,8 rad/s. NULL enquanto espera. */
static bool espera_parar(void)
{
    leitura_t x;
    controle_leitura(&x);
    if (s_quieto_ms == 0) s_th_min = s_th_max = x.t2;
    s_th_min = fminf(s_th_min, x.t2), s_th_max = fmaxf(s_th_max, x.t2);
    s_quieto_ms = s_th_max - s_th_min < PARADO_RAD ? s_quieto_ms + TICK_MS : 0;
    if (s_quieto_ms < PARADO_MS && s_ms < ESPERA_MAX_MS) return false;
    controle_zera_pendulo();
    saida_aviso("%s: θ2 = π (pêndulo %s embaixo, %.1f s esperando); homing...", operacao_pedido_nome(s_ped),
                s_quieto_ms >= PARADO_MS ? "parado" : "AINDA BALANÇANDO", s_ms * 1e-3);
    return true;
}

/* PARTIDA: lado do swing-up e liga o controle. -auto: pelo sinal do offset do topo (ensaio.lado_auto ·
 * sinal(trim.valor)), sorteado (RNG de hardware) se lado_auto = 0 ou offset zero. Lote: alterna +π, −π, ...
 * Fica na config em uso, como um ini -set ensaio.lado (o ini -show mostra). */
static const char *partida(void)
{
    int lado;
    if (s_ped == PED_LOTE) {
        lado = (s_rodada % 2 == 0) ? 1 : -1;
        saida_aviso("lote %d/%d: sobe por %s", s_rodada + 1, s_n, lado > 0 ? "+π" : "−π");
    } else {
        lado = embarcado_lado_auto();
        const bool sorteado = lado == 0;
        if (sorteado) lado = (esp_random() & 1U) ? 1 : -1;
        const double off = embarcado_offset_topo();
        saida_aviso("-auto: lado %+d (sobe por %s) %s; offset do topo %+.4f rad (%+.2f°); start", lado,
                    lado > 0 ? "+π" : "−π", sorteado ? "sorteado" : "pelo sinal do offset (ensaio.lado_auto)", off,
                    off * 180 / PI);
    }
    if (!embarcado_config(lado > 0 ? "ensaio.lado=1" : "ensaio.lado=-1")) return "não deu para mudar o lado";
    const char *e = embarcado_liga(1);
    if (e) return e;
    saida_aviso("controle ligado: esperando a condição de partida");
    return NULL;
}

/* ENSAIO (lote): true quando a rodada acabou (o resultado já foi contado). */
static bool ensaio_acabou(void)
{
    if (embarcado_ativo() || s_ms < PARTIDA_MS) return false;
    ensaio_resultado r;
    if (!embarcado_ultimo_resultado(&r)) return true;
    const int lado = (s_rodada % 2 == 0) ? 1 : -1, j = lado > 0 ? 0 : 1;
    s_feitas[j]++;
    s_quedas[j] += r.quedas;
    if (r.t_topo >= 0) s_subiram[j]++, s_soma_topo[j] += r.t_topo;
    const bool limpa = r.t_topo >= 0 && r.t_topo < 1.0 && r.quedas == 0;
    s_limpas[j] += limpa;
    saida_aviso("lote %d/%d %s: %s, topo em %.2f s, %d quedas, %d%% no topo, driver %.1f -> %.1f °C (%s)",
                s_rodada + 1, s_n, lado > 0 ? "+π" : "−π", limpa ? "LIMPA" : r.partiu ? "ruim" : "não partiu",
                r.t_topo, r.quedas, r.pct_topo, r.temp_ini, r.temp_fim, r.motivo);
    return true;
}

static void lote_inicio(void)
{
    s_n = (int)s_arg;
    s_rodada = 0;
    for (int j = 0; j < 2; j++) s_feitas[j] = s_limpas[j] = s_quedas[j] = s_subiram[j] = 0, s_soma_topo[j] = 0;
    embarcado_ensaio_atual(&s_lado0, &s_dur0);
    char par[40];
    snprintf(par, sizeof(par), "ensaio.duracao=%d", s_dur);
    embarcado_config(par);
    saida_aviso("lote: %d subidas de %d s alternando o lado (-stop interrompe)", s_n, s_dur);
}

static void lote_fim(void)
{
    for (int j = 0; j < 2; j++)
        saida_aviso("lote, lado %s: %d/%d limpas (topo < 1 s e 0 quedas), topo médio %.2f s, %d quedas no total",
                    j == 0 ? "+π" : "−π", s_limpas[j], s_feitas[j],
                    s_subiram[j] ? s_soma_topo[j] / s_subiram[j] : -1.0, s_quedas[j]);
    char par[40];
    snprintf(par, sizeof(par), "ensaio.lado=%d", s_lado0);
    embarcado_config(par);
    snprintf(par, sizeof(par), "ensaio.duracao=%g", s_dur0);
    embarcado_config(par);
}

/* Um tick da máquina. Devolve o próximo estado; *erro != NULL termina a operação com falha. */
static op_estado passo(op_estado e, const char **erro)
{
    switch (e) {
        case OP_ESPERA_PARAR:
            return espera_parar() ? OP_HOMING : e;

        case OP_HOMING: {
            if (s_ms == 0) {   // entrada
                if (!controle_homing()) *erro = "a malha está rodando";
                return e;
            }
            if (controle_estado() == EST_HOMING) return e;
            if (controle_estado() != EST_PRONTO) {
                *erro = controle_erro()[0] ? controle_erro() : "o homing não terminou em READY";
                return e;
            }
            int32_t perdidos;
            bool solto;
            if (controle_desvio_homing(&perdidos, &solto))   // ±2-3 passos é a repetibilidade das chaves
                saida_aviso("passos perdidos desde o último homing: %+ld (%+.2f°)%s", (long)perdidos,
                            perdidos / (double)PASSOS_POR_RAD * 180 / PI,
                            solto ? " - o driver desligou no meio: o braço pode ter sido mexido" : "");
            curso();
            if (s_ped == PED_EXCITA) return OP_EXCITA;
            return s_ped == PED_HOME ? OP_LIVRE : depois_do_homing();
        }

        case OP_ZERO:
            *erro = inclina_roda(false);
            return OP_PARTIDA;

        case OP_INCLINA:
            *erro = inclina_roda(true);
            return OP_LIVRE;

        case OP_CALIBRA:
            *erro = ident_calibra();
            return OP_LIVRE;

        case OP_IDENT:
            *erro = ident_roda(s_arg);
            return OP_LIVRE;

        case OP_EXCITA:
            *erro = excitacao_roda((int)s_arg);
            return OP_LIVRE;

        case OP_PARTIDA:
            *erro = partida();
            return s_ped == PED_LOTE ? OP_ENSAIO : OP_LIVRE;

        case OP_ENSAIO:
            if (!ensaio_acabou()) return e;
            if (++s_rodada >= s_n) return OP_LIVRE;
            return OP_HOMING;   // o driver desliga no fim de cada ensaio: homing de novo

        case OP_LIVRE:
            break;
    }
    return OP_LIVRE;
}

static op_estado primeiro_estado(op_pedido p)
{
    switch (p) {
        case PED_HOME: return OP_HOMING;
        case PED_AUTO: return OP_ESPERA_PARAR;
        case PED_LOTE: return OP_ESPERA_PARAR;
        case PED_INCLINA: return OP_INCLINA;
        case PED_CALIBRA: return OP_CALIBRA;
        case PED_IDENT: return OP_IDENT;
        case PED_EXCITA: return controle_estado() == EST_PRONTO ? OP_EXCITA : OP_HOMING;
    }
    return OP_LIVRE;
}

/* O que fica para trás num -stop ou num erro: o braço não fica se mexendo nem o ensaio ligado. */
static void limpa(op_estado e)
{
    if (embarcado_ativo()) embarcado_desliga();
    if (e == OP_HOMING || e == OP_ZERO || e == OP_INCLINA || e == OP_EXCITA) controle_habilita(false);
}

static void tarefa(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const op_pedido p = s_ped;
        if (p == PED_LOTE) lote_inicio();
        op_estado e = primeiro_estado(p);
        entra(e);
        const char *erro = NULL;
        TickType_t ultimo = xTaskGetTickCount();
        while (e != OP_LIVRE) {
            if (s_aborta) {
                limpa(e);
                saida_aviso("%s interrompido (-stop) em: %s", operacao_pedido_nome(p), nome_estado(e));
                break;
            }
            op_estado prox = passo(e, &erro);
            if (erro) {
                limpa(e);
                saida_erro("%s: erro em %s: %s", operacao_pedido_nome(p), nome_estado(e), erro);
                break;
            }
            if (prox != e) {
                entra(prox);
                e = prox;
                continue;   // a entrada do próximo estado já neste tick
            }
            vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(TICK_MS));
            s_ms += TICK_MS;
        }
        if (p == PED_LOTE) lote_fim();
        if (!erro && !s_aborta) saida_aviso("%s: terminado", operacao_pedido_nome(p));
        entra(OP_LIVRE);
        taskENTER_CRITICAL(&s_mux);
        s_ocupada = false, s_aborta = false;
        taskEXIT_CRITICAL(&s_mux);
    }
}

void operacao_init(void)
{
    // núcleo 0, abaixo da comunicação (10) e do shell (9): as rotinas bloqueantes (inclina, ident) usam o
    // xTaskDelayUntil de 10 ms e não seguram o núcleo
    xTaskCreatePinnedToCore(tarefa, "operacao", 6144, NULL, 5, &s_tarefa, 0);
}
