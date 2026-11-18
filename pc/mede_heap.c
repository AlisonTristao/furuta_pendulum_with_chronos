/* Heap que o controlador pede na criação, por solver (o mesmo controlador_cria do bench do ESP32).
 *
 *   mede_heap.exe <config.ini> [secao.chave=valor ...]
 *
 * Conta malloc/calloc/realloc pelo --wrap do linker (makefile). No PC os ponteiros têm 8 bytes (no ESP32, 4):
 * as estruturas do acados ficam um pouco maiores aqui, então o número é um limite superior para o ESP32. */
#include "config.h"
#include "controlador.h"

#include <stdio.h>
#include <stdlib.h>

static size_t g_total, g_n, g_maior;
void *__real_malloc(size_t n);
void *__real_calloc(size_t a, size_t b);
void *__real_realloc(void *p, size_t n);
static void conta(size_t n)
{
    g_total += n, g_n++;
    if (n > g_maior) g_maior = n;
}
void *__wrap_malloc(size_t n) { return conta(n), __real_malloc(n); }
void *__wrap_calloc(size_t a, size_t b) { return conta(a * b), __real_calloc(a, b); }
void *__wrap_realloc(void *p, size_t n) { return conta(n), __real_realloc(p, n); }

int main(int argc, char **argv)
{
    config cfg;
    const char *saida;
    if (argc < 2 || config_le_args(argc, argv, &cfg, &saida)) {
        fprintf(stderr, "uso: %s <config.ini> [secao.chave=valor ...]\n", argv[0]);
        return 2;
    }
    const char *nome[] = {"chronos", "acados"};
    for (int s = 0; s < 2; s++) {
        config c = cfg;
        c.mpc.solver = s ? MPC_ACADOS : MPC_CHRONOS;
        double x[4] = {0, 3.14159265358979 + 0.02, 0, 0};
        controlador ctl;
        g_total = g_n = g_maior = 0;
        if (controlador_cria(&ctl, &c, x)) {
            printf("%s: falha ao criar\n", nome[s]);
            continue;
        }
        printf("%-8s heap pedido na criação: %zu B em %zu alocações, maior bloco %zu B\n", nome[s], g_total, g_n,
               g_maior);
        controlador_libera(&ctl);
    }
    return 0;
}
