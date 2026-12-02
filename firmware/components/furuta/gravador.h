// Gravador do ensaio na PSRAM, para baixar depois do ensaio (ensaio_real/baixa_ensaio.py -> .mat). A telemetria ao vivo
// (tópico controle, 50 Hz, pelo Wi-Fi) perde amostras quando a fila enche e chega em rajadas; aqui fica tudo.
//
// Duas séries, desde a 1ª amostra do controle (t = 0, a mesma do tópico controle) até o fim do ensaio:
//   rápida  a malha de 1 kHz, a cada 1000/hz ms (furuta -grava <hz>): t, θ1, θ2 (o do firmware: contínuo, π =
//           embaixo), dθ1 (velocidade mandada ao motor), dθ2 (observador do encoder), θ̈1 pedida pelo controle
//   lenta   cada período do MPC: o que vai no tópico controle (θ2 como o controle vê, 0 = topo; dθ2 estimado)
// No furuta -sim só a lenta (a planta simulada só existe nos instantes do MPC).
//
// Despejo pelo terminal, em blocos que cabem numa resposta (2 KB): furuta -grava_info e furuta -dump <série> <i0>.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "controle.h"
#include "embarcado.h"

#define GRAV_MAX_S 65            // duração máxima gravada [s] (ensaio.duracao do lote vai até 60)
#define GRAV_RAPIDA_CAMPOS 6
#define GRAV_LENTA_CAMPOS 12

void gravador_init(void);        // aloca na PSRAM (~1,9 MB); sem PSRAM o gravador fica desligado
bool gravador_taxa(int hz);      // taxa da série rápida: divisor de 1000 (1000, 500, 250, 200, 100, ...); 0 desliga
int gravador_hz(void);

// Começa uma gravação nova (apaga a anterior). t0_us: esp_timer da amostra do controle que é t = 0. rapida: grava
// também a malha de 1 kHz. Ts: período do MPC. cfg: resumo da configuração (vai junto no .mat).
void gravador_inicia(int64_t t0_us, bool rapida, double Ts, const char *cfg);
void gravador_para(void);
bool gravador_gravando(void);
void gravador_rapida(int64_t agora_us, const leitura_t *x, float a_cmd);   // a malha de 1 kHz, a cada ms
void gravador_lenta(const telemetria_t *tl);                              // a tarefa do MPC, a cada período

// Texto do furuta -grava_info e do furuta -dump <serie> <i0> (0 = rápida, 1 = lenta). Devolve o tamanho escrito.
int gravador_info(char *buf, int n);
int gravador_bloco(int serie, int i0, char *buf, int n);
