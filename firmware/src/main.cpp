// Pêndulo de Furuta no ESP32-S3: app_main e a comunicação com o TraceView, um dispositivo TraceKit "furuta" pela USB
// nativa (Serial, sem criptografia). O núcleo em C (malha, motor, encoder, MPC) está em components/furuta.
//
// Terminal (help lista tudo):
//   furuta -origem | -zera | -driver <0|1> | -status           malha interna (controle.c)
//   furuta -start | -dry | -bench | -sim                       ensaio (embarcado.c): controle, a seco, benchmark, simulado
//   furuta -stop                                               para o ensaio e interrompe a operação em andamento
//   furuta -grava <hz> | -grava_info | -dump <0|1> <i0>        último ensaio gravado na PSRAM (gravador.c), baixado
//                                                              pelo ensaio_real/baixa_ensaio.py (.mat)
//   Operações (operacao.c: máquina de estados numa tarefa; o comando volta na hora, o andamento sai no log):
//   furuta -home                                               homing pelos fins de curso
//   furuta -auto                                               zera + homing + calibração + lado pelo offset + start
//   furuta -lote <n>, <s>                                      n subidas alternando o lado
//   furuta -inclina                                            varredura do braço: inclinação da mesa (inclina.c)
//   furuta -calibra | -ident <l2>                              oscilação livre: zero do θ2 | I2, mu2 (ident.c)
//   furuta -excita <n> | -excita_usa | -excita_grava | -excita_esquece   identificação do [fisico] (excitacao.c)
//   ini -set <secao.chave=valor> | -show | -reset             configuração (chaves do comum/furuta.ini; listas com
//                                                              espaço: ini -set mpc.Q=10 100 5 1). Não é "cfg": esse
//                                                              módulo é da TraceKit (configurações no NVS)
//   pinos -entradas | -i2c | -motor                            teste de bancada (pinos.c)
//   btp -bootloader                                            da TraceKit: modo de gravação da ROM por 30 s (sem BOOT)
// Tópicos:
//   controle  a cada período do MPC durante o ensaio (evento): t, θ1, θ2 ([-π, π), 0 = topo), dθ1, dθ2 (estimado), u, a, n_qp, n_it,
//             t_calc, estouros
//   sensores  leitura da malha de 1 kHz, até 125 Hz (também fora do ensaio)
//   maquina   texto: operação, estado da malha, erro, fase do ensaio, chaves, nFAULT, encoder
//
// Tarefas: comms (prioridade 10) e shell da TraceKit no núcleo 0, abaixo da malha de 1 kHz (configMAX - 2); a
// operação (5) e a telemetria (4) também no núcleo 0. O núcleo 1 fica só com o MPC.
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include <TraceKit.h>

#include <cmath>

extern "C" {
#include "controle.h"
#include "embarcado.h"
#include "encoder.h"
#include "excitacao.h"
#include "gravador.h"
#include "operacao.h"
#include "pinos.h"
#include "saida.h"
#include "stepper.h"
#include "termopar.h"
}

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr float kPi = 3.14159265358979f;

// Faixas dos eixos no TraceView (.f32(nome, unidade, min, max)): os limites do sistema com 20% de folga
constexpr double kFolga = 1.2;
constexpr double kTheta1 = 1.8 * kFolga;    // curso do braço: meio curso medido 1,71 rad
constexpr double kVel = 25 * kFolga;     // V_MAX da malha (dθ1) [rad/s]
constexpr double kVel2 = 40 * kFolga;    // ensaio.dtheta2_aborta [rad/s]
constexpr double kU = 2.5 * kFolga;      // torque virtual: mpc.u_max padrão 2,5 [N·m]
constexpr double kAcel = 300 * kFolga;   // A_MAX da malha [rad/s²]
constexpr double kAng = kPi * kFolga;    // θ2 em [-π, π)
constexpr double kAngHist = 1.5 * kPi * kFolga;   // θ2 com histerese em [-3π/2, 3π/2]

float wrap(float a) { return a - 2.0f * kPi * std::floor((a + kPi) / (2.0f * kPi)); }

// θ2 do envio ao TraceView: tira voltas inteiras só quando passa de ±3π/2 (deitado, depois de uma volta a mais).
// O corte seco em ±π cai bem embaixo, onde o pêndulo passa o tempo todo; com a histerese ele não salta nem embaixo
// (±π) nem no topo (0), só quando gira de verdade. Só no envio: a malha continua com o contínuo.
float wrap_histerese(float a) {
    static float voltas = 0.0f;   // múltiplo de 2π já descontado (só a tarefa comms chama)
    float y = a - voltas;
    while (y > 1.5f * kPi) voltas += 2.0f * kPi, y -= 2.0f * kPi;
    while (y < -1.5f * kPi) voltas -= 2.0f * kPi, y += 2.0f * kPi;
    return y;
}

class Furuta : public tracekit::App {
public:
    tracekit::DeviceConfig config() const override {
        return {
            .name = "furuta",   // no TCP: furuta.local
            // Link salvo no NVS (btp -link_set tcp|serial e btp -reboot); Serial sem nada salvo ou se o TCP não sobe
            // (sem chave). Saída de emergência, se o Wi-Fi salvo não conecta: fim de curso negativo apertado no boot
            // força a Serial (controle_init já leu as chaves).
            .link = controle_fim_neg() ? tracekit::Link::Serial : tracekit::Link::FromSettings,
            .fallback = tracekit::Link::Serial,
            .memory = tracekit::Memory::Medium,
            .comms = {.core = 0, .priority = 10U, .period_ms = 1U},
            .shell = {.core = 0},
            .serial_port = tracekit::SerialPort::Usb,   // TinyUSB CDC na USB nativa
            .serial_cleartext = true,   // a Serial fica em claro mesmo com a chave; o TCP é sempre cifrado
#ifdef FURUTA_DEBUG_BOOT
            .debug_log = true,   // esp32s3_debug: etapas do begin(), heap e pilhas no console USB-JTAG
#endif
            // recovery (padrão): btp -recovery / File → Upload Firmware no TraceView, pelo Wi-Fi (ota_0 da tabela)
        };
    }
    // Chave do TCP: data/furuta.key (provision_key.py), importada para o NVS no primeiro boot. LittleFS na partição
    // "storage" (wifi.txt, a chave antes da importação).
    tracekit::StorageConfig storage() const override { return {.key_file = "furuta.key"}; }

    void commands(tracekit::Commands& c) override {
        c.module("furuta", "Pêndulo: malha interna, operações e ensaio")
            .add("home", [] { return pede(PED_HOME); }, "furuta -home: homing pelos fins de curso (liga o driver)")
            .add("auto", [] { return pede(PED_AUTO); },
                 "furuta -auto: zera (pêndulo parado embaixo), homing, zero pela oscilação (inclinacao.pontos), lado "
                 "do swing-up pelo sinal do offset do topo (ensaio.lado_auto) e start")
            .add("lote", [](uint8_t n, uint8_t dur) { return pede(PED_LOTE, n, dur); },
                 "furuta -lote <n>, <s>: n subidas de s segundos alternando o lado (+π, −π, ...); no log, uma linha por "
                 "subida e o resumo por lado")
            .add("inclina", [] { return pede(PED_INCLINA); },
                 "furuta -inclina: varre o braço e mede a inclinação da mesa, gravada na flash (após o homing, pêndulo "
                 "pendurado; ~1 min: deixe o motor esfriar antes do start)")
            .add("calibra", [] { return pede(PED_CALIBRA); },
                 "furuta -calibra: zero do θ2 pelo centro da oscilação livre (solte de 30-60°; até ~50 s)")
            .add("ident", [](float l2) { return pede(PED_IDENT, l2); },
                 "furuta -ident <l2 medido [m]>: oscilação livre com o braço travado -> I2 e mu2 (até ~50 s)")
            .add("excita", [](uint8_t n) { return pede(PED_EXCITA, n); },
                 "furuta -excita <n>: n ensaios do braço em multisseno com o pêndulo pendurado (faz o homing se precisar; "
                 "excita.duracao s cada) -> regressão robusta do [fisico]; depois -excita_usa ou -excita_grava")
            .add("teste_motor", [](float A, float w, uint8_t n) {
                if (operacao_ocupada() || embarcado_ativo()) return err("tem um ensaio ou operação rodando");
                if (!controle_teste_motor(A, w, n)) return err("só em READY (faça o -home), A <= 1500, 1 < w < 100, n 1-20");
                tracekit::printf("teste_motor: a = %.0f cos(%.1f t), v máx %.1f rad/s, curso ±%.2f rad, %d ciclos\n",
                                 (double)A, (double)w, (double)(A / w), (double)(A / (w * w)), n);
                return uint8_t{RESULT_OK};
            }, "furuta -teste_motor <A [rad/s²]>, <w [rad/s]>, <ciclos>: senoide no braço (após o -home); o -home seguinte "
               "mostra os passos perdidos")
            .add("excita_usa", [] { return usa_excita(false); },
                 "furuta -excita_usa: o [fisico] do último -excita na configuração em uso (até o reset)")
            .add("excita_grava", [] { return usa_excita(true); },
                 "furuta -excita_grava: idem e grava na flash (vale no boot, por cima do furuta.ini)")
            .add("excita_esquece", [] {
                if (!embarcado_fisico_esquece()) return err("não deu para apagar da flash");
                tracekit::printf("[fisico] da flash apagado: no próximo boot (ou ini -reset) vale o do furuta.ini\n");
                return uint8_t{RESULT_OK};
            }, "furuta -excita_esquece: apaga o [fisico] gravado pelo -excita_grava")
            .add("stop", [] {
                operacao_aborta();
                embarcado_desliga();
                return uint8_t{RESULT_OK};
            }, "furuta -stop: para o ensaio e interrompe a operação em andamento")
            .add("origem", [] { return origem(); }, "furuta -origem: θ1 = 0 aqui, sem homing (limite ±0,5 rad)")
            .add("zera", [] {
                if (operacao_ocupada()) return err("tem uma operação rodando");
                controle_zera_pendulo();
                tracekit::printf("θ2 = π (pêndulo parado embaixo)\n");
                return uint8_t{RESULT_OK};
            }, "furuta -zera: pêndulo parado embaixo, θ2 = π")
            .add("driver", [](uint8_t on) { return driver(on); }, "furuta -driver <0|1>: desliga/liga o DRV8825")
            .add("status", [] { return status(); }, "furuta -status: operação, estado, chaves, encoder, ensaio")
            .add("start", [] { return liga(1); }, "furuta -start: controle (após o homing; espera a partida)")
            .add("dry", [] { return liga(2); }, "furuta -dry: a seco (calcula com os sensores, sem motor)")
            .add("bench", [] { return liga(3); }, "furuta -bench: tempo do MPC com a config em uso (planta simulada)")
            .add("sim", [] { return liga(4); },
                 "furuta -sim: ensaio simulado em tempo real (planta da seção [sim]), com telemetria; sem motor")
            .add("ext", [] { return ext(); },
                 "furuta -ext: controle pelo PC (após o homing): espera a partida como o -start, publica cada amostra "
                 "no tópico controle e aplica o furuta -a do PC (ensaio_real/ext_ctl.exe pela ponte TCP do TraceView, link "
                 "Serial). Na telemetria, t_calc = atraso amostra->comando [ms] e estouros = comandos atrasados")
            .add("ext_cfg", [](uint8_t parte) { return ext_cfg(parte); },
                 "furuta -ext_cfg <parte>: configuração para o PC (ini -set da sessão, [fisico] e inclinação da flash, "
                 "θ1 do homing, trim) em pedaços: \"ext_cfg <parte>/<total>: ...\"")
            .add("a", [](uint32_t k, float a, float u) {
                // caminho de 50 Hz: sem printf nem log (cada linha a mais disputa o link com a telemetria)
                return embarcado_ext_comando((int)k, a, u) ? uint8_t{RESULT_OK} : uint8_t{RESULT_ERROR};
            }, "furuta -a <k>, <a [rad/s²]>, <u [N·m]>: comando do PC para a amostra k (só no -ext)")
            .add("grava", [](uint16_t hz) {
                if (gravador_gravando()) return err("gravando: espere o fim do ensaio");
                if (!gravador_taxa(hz)) return err("hz: divisor de 1000 (1000, 500, 250, 200, 100, ...) ou 0");
                tracekit::printf("série rápida a %d Hz nos próximos ensaios%s\n", gravador_hz(),
                                 hz ? "" : " (desligada: só a do MPC)");
                return uint8_t{RESULT_OK};
            }, "furuta -grava <hz>: taxa da gravação da malha na PSRAM (padrão 1000; 0 = só a do MPC). O último ensaio "
               "fica gravado inteiro: ensaio_real/baixa_ensaio.py baixa e salva o .mat")
            .add("grava_info", [] { return grava_info(); },
                 "furuta -grava_info: o que está gravado (amostras, taxas, campos, configuração do ensaio)")
            .add("dump", [](uint8_t serie, uint32_t i0) { return dump(serie, i0); },
                 "furuta -dump <0|1> <i0>: bloco da série rápida (0) ou lenta (1) a partir da amostra i0, em base64 "
                 "com CRC32 (para o ensaio_real/baixa_ensaio.py)");
        c.module("ini", "Configuração do controle (chaves do comum/furuta.ini)")
            .add("set", [](const char* par) { return set(par); },
                 "ini -set <secao.chave=valor>: ex. mpc.Np=8; listas com espaço: mpc.Q=10 100 5 1")
            .add("show", [] { return show(); }, "ini -show: configuração em uso")
            .add("reset", [] {
                if (embarcado_ativo() || operacao_ocupada()) return err("tem um ensaio ou operação rodando");
                embarcado_config_padrao();
                return show();
            }, "ini -reset: volta ao comum/furuta.ini embutido");
        c.module("pinos", "Teste de bancada dos pinos")
            .add("entradas", [] {
                pinos_entradas();
                return uint8_t{RESULT_OK};
            }, "pinos -entradas: níveis crus das chaves e do nFAULT")
            .add("i2c", [] {
                pinos_i2c();
                return uint8_t{RESULT_OK};
            }, "pinos -i2c: scan do barramento e encoder detectado")
            .add("motor", [] {
                if (operacao_ocupada()) return err("tem uma operação rodando");
                const char* e = pinos_motor();
                return e ? err(e) : uint8_t{RESULT_OK};
            }, "pinos -motor: 1/8 de volta em cada micropasso (só em IDLE)");
    }

    void topics(tracekit::Topics& t) override {
        controle_ = t.topic("controle", tracekit::OnEvent)
                        .f32("t", "s")
                        .f32("theta1", "rad", -kTheta1, kTheta1)
                        .f32("theta2", "rad", -kAng, kAng)   // em [-π, π): 0 = topo
                        .f32("dtheta1", "rad/s", -kVel, kVel)
                        .f32("dtheta2", "rad/s", -kVel2, kVel2)
                        .f32("u", "N·m", -kU, kU)
                        .f32("a", "rad/s²", -kAcel, kAcel)
                        .u8("n_qp")
                        .range(0, 10 * kFolga)
                        .u8("n_it")
                        .range(0, 100 * kFolga)
                        .f32("t_calc", "ms", 0, 20 * kFolga)
                        .u16("estouros")
                        .f32("trim", "rad", -0.1, 0.1)   // trim do zero do θ2 (seção [trim] do furuta.ini)
                        .fill([this](tracekit::Sample& s) {
                            telemetria_t tl;
                            taskENTER_CRITICAL(&mux_);
                            tl = tel_;
                            taskEXIT_CRITICAL(&mux_);
                            s.put("t", tl.t)
                                .put("theta1", tl.x[0])
                                .put("theta2", wrap(tl.x[1]))
                                .put("dtheta1", tl.x[2])
                                .put("dtheta2", tl.x[3])
                                .put("u", tl.u)
                                .put("a", tl.a)
                                .put("n_qp", tl.n_qp)
                                .put("n_it", tl.n_it)
                                .put("t_calc", tl.t_calc_ms)
                                .put("estouros", tl.estouros)
                                .put("trim", tl.trim);
                        });
        t.topic("sensores", tracekit::Hz(125))   // 8 ms: período inteiro no agendador de 1 ms
            .f32("theta1", "rad", -kTheta1, kTheta1)
            .f32("theta2", "rad", -kAngHist, kAngHist)     // só no envio: voltas tiradas com histerese (wrap_histerese)
            .f32("theta2_topo", "rad", -kAng, kAng)        // θ2 em [-π, π): 0 = topo
            .f32("dtheta1", "rad/s", -kVel, kVel)
            .f32("dtheta2", "rad/s", -kVel2, kVel2)
            .fill([](tracekit::Sample& s) {
                leitura_t x;
                float xs[4];
                if (embarcado_sim_leitura(xs)) {   // furuta -sim: o que a planta simulada mede
                    x.t1 = xs[0], x.t2 = xs[1], x.dt1 = xs[2], x.dt2 = xs[3];
                } else {
                    controle_leitura(&x);
                }
                s.put("theta1", x.t1)
                    .put("theta2", wrap_histerese(x.t2))
                    .put("theta2_topo", wrap(x.t2))
                    .put("dtheta1", x.dt1)
                    .put("dtheta2", x.dt2);
            });
        t.topic("temperatura", tracekit::Hz(2))   // termopar do driver (MAX6675; termopar.c): NAN sem leitura
            .f32("driver", "°C", 0, 120)
            .fill([](tracekit::Sample& s) { s.put("driver", termopar_temp()); });
        t.text("maquina", tracekit::Hz(2), [](tracekit::Text& out) {
            estado_t e = controle_estado();
            out.printf("operação %s | malha %s%s%s | ensaio %s | fim_neg %d fim_pos %d nFAULT %d | encoder %s | "
                       "limite θ1 %.3f rad | driver %.1f °C (%s)",
                       operacao_nome(), controle_estado_nome(e), controle_erro()[0] ? " - " : "", controle_erro(),
                       embarcado_fase_nome(embarcado_fase()), controle_fim_neg(), controle_fim_pos(),
                       controle_falha_driver(), encoder_nome(), (double)controle_limite(), (double)termopar_temp(),
                       termopar_estado());
        });
    }

    // Tarefa da telemetria: cada amostra do MPC vira um evento do tópico controle. A comms (prioridade maior, mesmo
    // núcleo) acorda no publish() e chama o fill() na hora, antes da próxima amostra (20 ms depois).
    void publica_telemetria() {
        telemetria_t tl;
        for (;;) {
            if (!embarcado_telemetria(&tl, 1000)) continue;
            taskENTER_CRITICAL(&mux_);
            tel_ = tl;
            taskEXIT_CRITICAL(&mux_);
            device().publish(controle_);
        }
    }

private:
    static uint8_t err(const char* motivo) {
        tracekit::log(tracekit::LogLevel::Error, "erro: %s", motivo);
        tracekit::printf("erro: %s\n", motivo);
        return RESULT_ERROR;
    }

    // Operação longa (operacao.c): só o pedido; a tarefa da operação faz o resto e escreve no log
    static uint8_t pede(op_pedido p, double arg = 0, int dur = 0) {
        const char* e = operacao_pede(p, arg, dur);
        if (e) return err(e);
        // pelo pedido e não pelo operacao_nome(): a tarefa ainda pode não ter saído de LIVRE
        tracekit::printf("%s: iniciado; andamento no log (furuta -stop interrompe)\n", operacao_pedido_nome(p));
        return RESULT_OK;
    }

    // Texto longo pelo terminal: o tracekit::printf formata até 1 KB por chamada (a resposta inteira vai até 2 KB)
    static void imprime(const char* txt, int n) {
        for (int i = 0; i < n; i += 900) tracekit::printf("%.*s", n - i < 900 ? n - i : 900, txt + i);
    }

    static uint8_t grava_info() {
        static char buf[2000];
        imprime(buf, gravador_info(buf, sizeof(buf)));
        return RESULT_OK;
    }

    static uint8_t dump(uint8_t serie, uint32_t i0) {
        if (gravador_gravando()) return err("gravando: espere o fim do ensaio");
        static char buf[2000];
        imprime(buf, gravador_bloco(serie, (int)i0, buf, sizeof(buf)));
        return RESULT_OK;
    }

    static uint8_t usa_excita(bool grava) {
        const char* e = excitacao_usa(grava);
        if (e) return err(e);
        return RESULT_OK;
    }

    static uint8_t origem() {
        if (embarcado_ativo() || operacao_ocupada()) return err("tem um ensaio ou operação rodando");
        controle_origem_aqui();
        if (controle_estado() != EST_PRONTO) return err(controle_estado_nome(controle_estado()));
        saida_aviso("pronto: meio curso %.4f rad, limite de software ±%.4f rad", (double)controle_meio_curso(),
                    (double)controle_limite());
        return RESULT_OK;
    }

    static uint8_t driver(uint8_t on) {
        // não desliga o driver no meio do controle nem de uma operação (o -stop é que interrompe)
        if (embarcado_ativo() || operacao_ocupada()) return err("tem um ensaio ou operação rodando");
        controle_habilita(on != 0U);
        tracekit::printf("driver %s (refaça o homing)\n", on ? "ligado" : "desligado");
        return RESULT_OK;
    }

    static uint8_t status() {
        leitura_t x;
        controle_leitura(&x);
        tracekit::printf("operação %s\n"
                         "malha %s %s | ensaio %s | fim_neg %d fim_pos %d nFAULT %d | encoder %s\n"
                         "θ1 %.4f θ2 %.4f dθ1 %.3f dθ2 %.3f | meio curso %.4f limite %.4f\n"
                         "driver %.2f °C (termopar: %s)\n",
                         operacao_nome(), controle_estado_nome(controle_estado()), controle_erro(),
                         embarcado_fase_nome(embarcado_fase()), controle_fim_neg(), controle_fim_pos(),
                         controle_falha_driver(), encoder_nome(), (double)x.t1, (double)x.t2, (double)x.dt1,
                         (double)x.dt2, (double)controle_meio_curso(), (double)controle_limite(),
                         (double)termopar_temp(), termopar_estado());
        return RESULT_OK;
    }

    static uint8_t liga(int modo) {
        if (operacao_ocupada()) return err("tem uma operação rodando (furuta -stop interrompe)");
        const char* e = embarcado_liga(modo);
        if (e) return err(e);
        saida_aviso("%s", modo == 1 ? "controle ligado: esperando a condição de partida"
                               : modo == 2 ? "a seco ligado"
                               : modo == 3 ? "bench rodando no núcleo 1"
                               : modo == 4 ? "simulação ligada (furuta -stop para)"
                                           : "externo ligado: esperando a condição de partida");
        return RESULT_OK;
    }

    // furuta -ext: liga o modo 5 (o PC pega a configuração antes, pelo furuta -ext_cfg)
    static uint8_t ext() {
        if (operacao_ocupada()) return err("tem uma operação rodando (furuta -stop interrompe)");
        if (controle_estado() != EST_PRONTO) return err("faça o homing antes (furuta -home)");
        return liga(5);
    }

    // furuta -ext_cfg <parte>: a configuração para o PC (embarcado_ext_cfg) em pedaços de até EXT_CFG_PEDACO
    // caracteres, cortados entre os "secao.chave=valor": a resposta de um comando pela ponte do TraceView é cortada
    // em ~200 caracteres. Imprime "ext_cfg <parte>/<total>: <pedaço>".
    static constexpr int EXT_CFG_PEDACO = 140;
    static uint8_t ext_cfg(int parte) {
        static char buf[1536];
        int n = embarcado_ext_cfg(buf, sizeof(buf));
        if (n >= (int)sizeof(buf)) return err("configuração grande demais (muitos ini -set)");
        int ini[32], fim[32], total = 0;   // pedaços [ini, fim), sem o ';' entre eles
        for (int i = 0; i < n && total < 32;) {
            int j = i, corte = -1;
            while (j < n && j - i <= EXT_CFG_PEDACO) {
                if (buf[j] == ';') corte = j;
                j++;
            }
            if (j >= n && j - i <= EXT_CFG_PEDACO) corte = n;   // o resto cabe
            if (corte <= i) return err("um secao.chave=valor maior que o pedaço");
            ini[total] = i, fim[total] = corte, total++;
            i = corte + 1;
        }
        if (parte < 0 || parte >= total) return err("parte inexistente");
        tracekit::printf("ext_cfg %d/%d: %.*s\n", parte, total, fim[parte] - ini[parte], buf + ini[parte]);
        return RESULT_OK;
    }

    static uint8_t set(const char* par) {
        if (embarcado_ativo() || operacao_ocupada()) return err("tem um ensaio ou operação rodando");
        if (!embarcado_config(par)) return err("chave desconhecida ou valor inválido (use secao.chave=valor)");
        tracekit::printf("ok: %s\n", par);
        return RESULT_OK;
    }

    static uint8_t show() {
        static char buf[1024];
        embarcado_config_texto(buf, sizeof(buf));
        tracekit::printf("%s\n", buf);
        return RESULT_OK;
    }

    tracekit::Topic controle_;
    telemetria_t tel_ = {};
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

Furuta app;
TraceKit device(app);

void tarefa_telemetria(void*) { app.publica_telemetria(); }

// Texto do núcleo em C (saida.h): terminal, e os avisos (1) e erros (2) também no painel de logs
void saida_tracekit(int aviso, const char* texto) {
    if (aviso) {
        tracekit::log(aviso == 2 ? tracekit::LogLevel::Error : tracekit::LogLevel::Info, "%s", texto);
        tracekit::printf("%s\n", texto);
    } else {
        tracekit::printf("%s", texto);
    }
}

}  // namespace

#ifdef FURUTA_BENCH_SERIAL
// esp32s3_bench: sem BTP/TinyUSB. O boot roda o furuta -bench (mesma tarefa mpc, mesma pilha) com o CHRONOS e
// com o acados e imprime no console USB-JTAG (pio device monitor). Para medir numa placa solta, sem o TraceView.
static void saida_console(int aviso, const char* texto) {
    if (aviso) printf("%s %s\n", aviso == 2 ? "!!" : "!", texto);
    else printf("%s", texto);
    fflush(stdout);
}

static void alocacao_falhou(size_t tam, uint32_t, const char* func) {
    esp_rom_printf("\n!!! alocação falhou: %u B (%s), heap livre %u B, maior bloco %u B\n", (unsigned)tam, func,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

static void sinal_de_vida(void*) {   // núcleo 0: distingue núcleo 1 preso de sistema inteiro travado
    for (int s = 0;; s += 5) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        printf("[vivo %d s, heap livre %u B]\n", s + 5, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
    }
}

static void bench_serial(const char* solver, const char* duracao) {
    char a[64], b[64];
    snprintf(a, sizeof a, "mpc.solver=%s", solver);
    snprintf(b, sizeof b, "ensaio.duracao=%s", duracao);
    printf("\n===== bench %s, %s s simulados =====\n", solver, duracao);
    if (!embarcado_config(a) || !embarcado_config(b)) printf("! config recusada\n");
    const char* r = embarcado_liga(3);
    if (r) printf("! bench recusado: %s\n", r);
    vTaskDelay(pdMS_TO_TICKS(200));
    while (embarcado_ativo()) vTaskDelay(pdMS_TO_TICKS(200));
}
#endif

extern "C" void app_main(void) {
    static const char* TAG = "furuta";
#ifdef FURUTA_BENCH_SERIAL
    for (int i = 30; i > 0; i--) {   // tempo para o monitor abrir (o upload do pio ainda demora após o reset)
        printf("bench pela serial em %d s\n", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    embarcado_init();
    saida_registra(saida_console);
    printf("heap livre no boot %u B, maior bloco %u B\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    heap_caps_register_failed_alloc_callback(alocacao_falhou);
    xTaskCreatePinnedToCore(sinal_de_vida, "vivo", 3072, nullptr, 3, nullptr, 0);
    bench_serial("acados", "0.2");   // 10 passos: rodadas curtas primeiro, para ter números mesmo se travar
    bench_serial("acados", "1");
    bench_serial("acados", "3");
    bench_serial("chronos", "30");
    printf("\n===== fim dos benches =====\n");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
#endif
#ifdef FURUTA_DEBUG_BOOT   // esp32s3_debug: o console (USB-JTAG) fica visível antes de o TinyUSB tomar a USB
    for (int i = 4; i > 0; i--) {
        ESP_LOGI(TAG, "boot: TraceKit em %d s", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif
    ESP_LOGI(TAG, "controle_init");
    controle_init();   // malha de 1 kHz e ISR dos passos no núcleo 0
    termopar_init();   // temperatura do driver (MAX6675), tarefa de 4 Hz no núcleo 0
    ESP_LOGI(TAG, "embarcado_init");
    embarcado_init();  // configuração = comum/furuta.ini embutido; tarefa do MPC no núcleo 1
    operacao_init();   // tarefa das operações longas (home, auto, lote, calibrações) no núcleo 0
    saida_registra(saida_tracekit);
    ESP_LOGI(TAG, "device.begin (a USB passa para o TinyUSB)");
    if (device.begin() != ESP_OK)   // sem USB não há como mostrar; no esp32s3_debug sai no console USB-JTAG
        ESP_LOGE(TAG, "device.begin: %s: %s", device.last_error().module, device.last_error().message);
    embarcado_inclinacao_carrega();   // a mesa medida pelo -inclina (NVS: a TraceKit inicializa no begin)
    xTaskCreatePinnedToCore(tarefa_telemetria, "telemetria", 4096, nullptr, 4, nullptr, 0);
}
