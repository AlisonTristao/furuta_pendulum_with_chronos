/* Controle do pêndulo real pelo PC: o mesmo controlador do ESP32 (comum/controlador.c, CHRONOS ou acados) rodando
 * aqui, ligado ao firmware pela ponte TCP local do TraceView (127.0.0.1:5170, JSON Lines).
 *
 *   ext_ctl.exe <config.ini> [saida.csv] [secao.chave=valor ...] [--porta 5170] [--dispositivo furuta]
 *
 * Antes: TraceView conectado à placa pelo link Serial (USB), ponte ligada nas Settings, furuta -home feito.
 * O ext_ctl assina o tópico controle, manda furuta -ext e aplica por cima do .ini a linha "ext_cfg:" da resposta
 * (os ini -set da placa e o que ela mudou: [fisico] e inclinação da flash, θ1 do homing, trim). A cada amostra k o
 * firmware publica o estado; aqui sai o θ̈1 para a amostra k+1 (furuta -a k, a, u), como o MPC embarcado faria.
 * Ctrl+C manda furuta -stop.
 *
 * CSV: k, t, θ1, θ2, dθ1, dθ2 (medido, θ2 contínuo), θ2_ctl, dθ2_ctl (como o controle viu), u, a, n_qp, n_it,
 *      t_calc_ms (aqui), atraso_ms (medido no firmware: amostra -> comando, do comando anterior), atrasados. */
#include "config.h"
#include "controlador.h"
#include "periodo.h"
#include "qlpv_mpc.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#define PI 3.14159265358979323846
#define LINHA_MAX 65536

static volatile int s_parar = 0;
static BOOL WINAPI ao_ctrl_c(DWORD tipo)
{
    (void)tipo;
    s_parar = 1;
    return TRUE;
}

/* ---- conexão com a ponte: linhas JSON ---- */
static SOCKET s_sock = INVALID_SOCKET;
static char s_buf[LINHA_MAX * 2];
static int s_n = 0;

static int envia(const char *linha)
{
    int n = (int)strlen(linha), ok = 0;
    while (ok < n) {
        int r = send(s_sock, linha + ok, n - ok, 0);
        if (r <= 0) return -1;
        ok += r;
    }
    return 0;
}

/* Próxima linha (sem o '\n') em `linha`. 1 = leu, 0 = nada em `espera_ms`, -1 = conexão caiu. */
static int le_linha(char *linha, int max, int espera_ms)
{
    for (;;) {
        char *nl = memchr(s_buf, '\n', s_n);
        if (nl) {
            int m = (int)(nl - s_buf);
            if (m >= max) m = max - 1;
            memcpy(linha, s_buf, m);
            linha[m] = '\0';
            int resto = s_n - (int)(nl - s_buf) - 1;
            memmove(s_buf, nl + 1, resto);
            s_n = resto;
            return 1;
        }
        if (s_n >= (int)sizeof(s_buf) - 1) s_n = 0;   /* linha gigante: descarta */
        fd_set fs;
        FD_ZERO(&fs);
        FD_SET(s_sock, &fs);
        struct timeval tv = {espera_ms / 1000, (espera_ms % 1000) * 1000};
        int r = select(0, &fs, NULL, NULL, &tv);
        if (r == 0) return 0;
        if (r < 0) return -1;
        int got = recv(s_sock, s_buf + s_n, (int)sizeof(s_buf) - 1 - s_n, 0);
        if (got <= 0) return -1;
        s_n += got;
    }
}

/* Início do valor da chave `nome` a partir de `p` (aceita espaços em volta do ':'), ou NULL. */
static const char *valor(const char *p, const char *nome)
{
    char chave[64];
    snprintf(chave, sizeof(chave), "\"%s\"", nome);
    for (const char *q = strstr(p, chave); q; q = strstr(q + 1, chave)) {
        const char *r = q + strlen(chave);
        while (*r == ' ' || *r == '\t') r++;
        if (*r != ':') continue;   /* era um valor string igual ao nome, não a chave */
        r++;
        while (*r == ' ' || *r == '\t') r++;
        return r;
    }
    return NULL;
}

/* Valor numérico da chave `nome` a partir de `p`. */
static int num(const char *p, const char *nome, double *v)
{
    const char *q = valor(p, nome);
    if (!q) return -1;
    char *fim;
    *v = strtod(q, &fim);
    return fim == q ? -1 : 0;
}

/* A chave `nome` é a string `s`, ou o literal `s` com aspas=0 (true/false). */
static int igual(const char *p, const char *nome, const char *s, int aspas)
{
    const char *q = valor(p, nome);
    if (!q) return 0;
    size_t n = strlen(s);
    if (aspas) return *q == '"' && strncmp(q + 1, s, n) == 0 && q[1 + n] == '"';
    return strncmp(q, s, n) == 0;
}

/* String JSON da chave `nome`, desfazendo os escapes (\n, \", \\, \uXXXX em UTF-8). */
static int texto(const char *p, const char *nome, char *out, int max)
{
    const char *q = valor(p, nome);
    if (!q || *q != '"') return -1;
    q++;
    int n = 0;
    while (*q && *q != '"' && n < max - 4) {
        if (*q != '\\') {
            out[n++] = *q++;
            continue;
        }
        q++;
        switch (*q) {
        case 'n': out[n++] = '\n'; break;
        case 'r': out[n++] = '\r'; break;
        case 't': out[n++] = '\t'; break;
        case 'u': {
            unsigned c = 0;
            for (int i = 1; i <= 4 && q[i]; i++) {
                char h = q[i];
                c = c * 16 + (unsigned)(h <= '9' ? h - '0' : (h | 32) - 'a' + 10);
            }
            q += 4;
            if (c < 0x80) out[n++] = (char)c;
            else if (c < 0x800) out[n++] = (char)(0xC0 | c >> 6), out[n++] = (char)(0x80 | (c & 0x3F));
            else out[n++] = (char)(0xE0 | c >> 12), out[n++] = (char)(0x80 | (c >> 6 & 0x3F)),
                 out[n++] = (char)(0x80 | (c & 0x3F));
            break;
        }
        default: out[n++] = *q; break;   /* \" \\ \/ */
        }
        if (*q) q++;
    }
    out[n] = '\0';
    return 0;
}

/* Espera a resposta do pedido `id` (as amostras que chegarem antes são descartadas: o controle ainda não existe). */
static int resposta(int id, char *linha, int max, int espera_ms)
{
    double fim = periodo_agora() + espera_ms * 1e-3;
    while (periodo_agora() < fim) {
        int r = le_linha(linha, max, 100);
        if (r < 0) return -1;
        double v;
        if (r == 1 && !valor(linha, "topic") && num(linha, "id", &v) == 0 && (int)v == id) return 0;
    }
    return -1;
}

static void manda_comando(const char *disp, const char *txt)
{
    char l[512];
    snprintf(l, sizeof(l), "{\"op\":\"command\",\"device\":\"%s\",\"text\":\"%s\"}\n", disp, txt);
    envia(l);
}

int main(int argc, char **argv)
{
    SetConsoleOutputCP(65001);
    int porta = 5170;
    const char *disp = "furuta";
    /* tira as opções --porta/--dispositivo antes do config_le_args (que trata o resto como o sim.exe) */
    int na = 0;
    for (int i = 0; i < argc; i++) {
        if (!strcmp(argv[i], "--porta") && i + 1 < argc) porta = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dispositivo") && i + 1 < argc) disp = argv[++i];
        else argv[na++] = argv[i];
    }
    argc = na;
    if (argc < 2) {
        fprintf(stderr, "uso: %s <config.ini> [saida.csv] [secao.chave=valor ...] [--porta 5170] [--dispositivo furuta]\n",
                argv[0]);
        return 2;
    }
    config cfg;
    const char *livre;
    if (config_le_args(argc, argv, &cfg, &livre)) return 1;

    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w) != 0) return 1;
    s_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct sockaddr_in end = {0};
    end.sin_family = AF_INET;
    end.sin_port = htons((u_short)porta);
    end.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(s_sock, (struct sockaddr *)&end, sizeof(end)) != 0) {
        fprintf(stderr, "não conectou em 127.0.0.1:%d: o TraceView está aberto, com a ponte ligada nas Settings?\n", porta);
        return 1;
    }
    BOOL sim = TRUE;   /* sem Nagle: cada comando sai na hora */
    setsockopt(s_sock, IPPROTO_TCP, TCP_NODELAY, (const char *)&sim, sizeof(sim));
    SetConsoleCtrlHandler(ao_ctrl_c, TRUE);
    periodo_prioridade_alta();

    static char linha[LINHA_MAX], saida[LINHA_MAX];
    if (le_linha(linha, sizeof(linha), 2000) != 1 || !igual(linha, "hello", "traceview", 1)) {
        fprintf(stderr, "a ponte não respondeu com o hello do TraceView\n");
        return 1;
    }
    char ped[512];
    /* rate = 1/Ts: o tópico controle é por evento, mas a placa reenvia a última amostra na taxa assinada (o padrão
     * da ponte, 1 kHz, enchia a USB e atrasava os comandos) */
    snprintf(ped, sizeof(ped), "{\"id\":1,\"op\":\"subscribe\",\"device\":\"%s\",\"topic\":\"controle\",\"rate\":%g}\n",
             disp, 1.0 / cfg.e.Ts);
    envia(ped);
    if (resposta(1, linha, sizeof(linha), 3000) || !igual(linha, "ok", "true", 0)) {
        fprintf(stderr, "subscribe recusado: %s\n", linha);
        return 1;
    }
    /* A configuração da placa em pedaços (a resposta de um comando pela ponte é cortada em ~200 caracteres):
     * "ext_cfg <parte>/<total>: secao.chave=valor;..." */
    int id = 2, total = 1;
    for (int parte = 0; parte < total; parte++, id++) {
        snprintf(ped, sizeof(ped),
                 "{\"id\":%d,\"op\":\"command\",\"device\":\"%s\",\"text\":\"furuta -ext_cfg %d\",\"wait_ms\":300}\n", id,
                 disp, parte);
        envia(ped);
        if (resposta(id, linha, sizeof(linha), 3000) || texto(linha, "output", saida, sizeof(saida))) {
            fprintf(stderr, "furuta -ext_cfg %d sem resposta: %s\n", parte, linha);
            return 1;
        }
        char cab[32];
        snprintf(cab, sizeof(cab), "ext_cfg %d/", parte);
        char *ec = strstr(saida, cab);
        if (!ec || sscanf(ec + strlen(cab), "%d", &total) != 1 || !(ec = strstr(ec, ": "))) {
            fprintf(stderr, "furuta -ext_cfg %d: resposta inesperada (firmware antigo?):\n%s\n", parte, saida);
            return 1;
        }
        ec += 2;
        ec[strcspn(ec, "\r\n")] = '\0';
        for (char *tok = strtok(ec, ";"); tok; tok = strtok(NULL, ";"))
            if (config_arg(&cfg, tok)) fprintf(stderr, "ext_cfg: não aplicou %s\n", tok);
    }
    /* degrau de θ1 na metade da duração (sim.degrau_graus), como o firmware faz no ensaio embarcado
     * (embarcado.c: config_degrau_sim). Faltava aqui: até 14/12 os ensaios pelo PC não tinham o degrau. */
    config_degrau_sim(&cfg);
    config_imprime(&cfg);
    printf("degrau de θ1: %+.3f rad em t = %.2f s\n", cfg.e.theta1_degrau, cfg.e.t_degrau);
    /* wait_ms curto: a partida leva pelo menos 1 s (pêndulo parado embaixo) */
    snprintf(ped, sizeof(ped), "{\"id\":%d,\"op\":\"command\",\"device\":\"%s\",\"text\":\"furuta -ext\",\"wait_ms\":300}\n",
             id, disp);
    envia(ped);
    if (resposta(id, linha, sizeof(linha), 3000) || !igual(linha, "ok", "true", 0)) {
        texto(linha, "error", saida, sizeof(saida)) == 0 || texto(linha, "output", saida, sizeof(saida)) == 0
            ? fprintf(stderr, "o firmware não ligou o modo externo:\n%s\n", saida)
            : fprintf(stderr, "furuta -ext sem resposta: %s\n", linha);
        return 1;
    }
    const ensaio *e = &cfg.e;
    printf("modo externo ligado na placa: esperando a partida (até 60 s; Ctrl+C manda furuta -stop)\n");
    fflush(stdout);

    FILE *out = livre ? fopen(livre, "w") : NULL;
    if (out)
        fprintf(out, "k,t,theta1,theta2,dtheta1,dtheta2,theta2_ctl,dtheta2_ctl,u,a,n_qp,n_it,t_calc_ms,atraso_ms,atrasados\n");
    controlador ctl;
    int criado = 0, k_ant = -1, buracos = 0, n = 0;
    double th2_ant = 0, voltas = 0, tc_soma = 0, tc_max = 0, at_soma = 0, at_max = 0;
    double ultimo = periodo_agora();
    const char *motivo = "a placa parou de publicar (fim do ensaio)";
    for (;;) {
        if (s_parar) {
            manda_comando(disp, "furuta -stop");
            motivo = "Ctrl+C (furuta -stop enviado)";
            break;
        }
        int r = le_linha(linha, sizeof(linha), 100);
        if (r < 0) {
            motivo = "a ponte fechou a conexão";
            break;
        }
        /* checado a cada linha: fora do ensaio a placa reenvia a última amostra, então nunca fica em silêncio */
        if (periodo_agora() - ultimo > (criado ? 1.0 : 65.0)) break;
        if (r == 0) continue;
        if (!igual(linha, "topic", "controle", 1)) continue;
        const char *v = valor(linha, "v");
        double t, x[4], atraso, atrasados;
        if (!v || *v != '{' || num(v, "t", &t) || num(v, "theta1", &x[0]) || num(v, "theta2", &x[1]) || num(v, "dtheta1", &x[2]) ||
            num(v, "dtheta2", &x[3]))
            continue;
        if (num(v, "t_calc", &atraso)) atraso = NAN;
        if (num(v, "estouros", &atrasados)) atrasados = NAN;
        int k = (int)lround(t / e->Ts);
        /* Sem evento novo a placa reenvia a última amostra na taxa assinada (a do ensaio anterior, ou toda zerada
         * antes do 1º): o ensaio começa só numa amostra de k pequeno que não seja a zerada, e repetidas não contam
         * para o "parou de publicar". */
        if (t == 0 && x[0] == 0 && x[1] == 0 && x[2] == 0 && x[3] == 0) continue;
        if (!criado && k > 2) continue;
        if (k <= k_ant) continue;                 /* repetida ou fora de ordem */
        ultimo = periodo_agora();
        /* θ2 chega em [-π, π) (0 = topo): desfaz as voltas (|Δθ2| < π por período) para o controle ver o contínuo */
        if (criado) {
            double d = x[1] - th2_ant;
            if (d > PI) voltas -= 2 * PI;
            else if (d < -PI) voltas += 2 * PI;
        }
        th2_ant = x[1];
        x[1] += voltas;
        if (!criado) {
            double t0 = periodo_agora();
            if (controlador_cria(&ctl, &cfg, x) != 0) {
                manda_comando(disp, "furuta -stop");
                motivo = "falha ao criar o controlador";
                break;
            }
            criado = 1;
            printf("partida em k = %d: controlador criado em %.1f ms\n", k, (periodo_agora() - t0) * 1e3);
        } else if (k != k_ant + 1) {
            buracos += k - k_ant - 1;
        }
        k_ant = k;
        double xv[4] = {x[0], x[1], x[2], x[3]};
        mpc_info in;
        double t0 = periodo_agora();
        double a = controlador_passo(&ctl, xv, k * e->Ts, &in);
        double tc = (periodo_agora() - t0) * 1e3;
        char cmd[128];
        snprintf(cmd, sizeof(cmd), "furuta -a %d, %.7g, %.7g", k, a, ctl.u);
        manda_comando(disp, cmd);
        n++;
        tc_soma += tc, tc_max = fmax(tc_max, tc);
        if (isfinite(atraso) && k > 0) at_soma += atraso, at_max = fmax(at_max, atraso);
        if (out)
            fprintf(out, "%d,%.4f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%.4f,%.3f,%.0f\n", k, t, x[0], x[1], x[2],
                    x[3], xv[1], xv[3], ctl.u, a, in.n_qp, in.n_it, tc, atraso, atrasados);
        if (!in.finito) {
            manda_comando(disp, "furuta -stop");
            motivo = "controle não finito (furuta -stop enviado)";
            break;
        }
    }
    printf("fim: %s\n", motivo);
    if (n)
        printf("%d amostras, %d perdidas no caminho | cálculo aqui médio %.2f ms, máx %.2f | atraso amostra->comando "
               "(firmware) médio %.2f ms, máx %.2f\n",
               n, buracos, tc_soma / n, tc_max, n > 1 ? at_soma / (n - 1) : 0, at_max);
    if (out) fclose(out);
    if (criado) controlador_libera(&ctl);
    closesocket(s_sock);
    WSACleanup();
    return 0;
}
