# Pêndulo de Furuta com CHRONOS

Swing-up e equilíbrio de um pêndulo de Furuta real com um **NMPC qLPV** resolvido pelo
[CHRONOS](https://github.com/arielmb94/CHRONOS-MPC) (ponto interior), reescrito em C e rodando embarcado num
**ESP32-S3**. O controle segue o artigo do ICIT 27 (modelo qLPV, laço iterativo dos ρ, terminal DLQR). O mesmo
código do controlador roda no simulador do PC e no firmware.

A operação é pelo [TraceView](https://github.com/AlisonTristao/TraceView): comandos num terminal e gráficos ao vivo,
pelo protocolo BTP numa única USB.

![Ensaios reais de 11/12/2026: embarcado x PC](ensaio_real/resultados/2026-12-11_embarcado_vs_pc.png)

---

## Conteúdo

- [Visão geral](#visão-geral)
- [Modelo do pêndulo](#modelo-do-pêndulo)
- [O controlador](#o-controlador)
- [Hardware](#hardware)
- [Clonar e compilar](#clonar-e-compilar)
- [Operação pelo TraceView](#operação-pelo-traceview)
- [Configuração (furuta.ini)](#configuração-furutaini)
- [Simulador no PC](#simulador-no-pc)
- [Organização do código](#organização-do-código)
- [Resultados](#resultados)

---

## Visão geral

```
                 USB nativa (TinyUSB CDC, BTP)
  TraceView  ◀──────────────────────────────▶  ESP32-S3
  terminal + gráficos                           │
                                                ├─ núcleo 0: malha de 1 kHz (motor de passo, encoder, chaves)
                                                │            comunicação BTP, shell, telemetria
                                                └─ núcleo 1: NMPC (CHRONOS) a cada Ts = 20 ms
```

- O **motor de passo** impõe a aceleração do braço (θ̈1). Uma malha de 1 kHz gera os passos, satura velocidade e
  aceleração e freia antes dos fins de curso.
- O **encoder magnético** (AS5600, I2C) mede o ângulo do pêndulo θ2. O ângulo do braço θ1 vem da contagem de passos.
- O **NMPC** calcula, a cada 20 ms, o torque virtual u. O firmware o converte na aceleração do braço pelo modelo.

## Modelo do pêndulo

Estado $x = (\theta_1, \theta_2, \dot\theta_1, \dot\theta_2)$, com θ1 o braço e θ2 o pêndulo ($\theta_2 = 0$ no
topo). Parâmetros agrupados:

$$
\alpha = I_1 + m_2 L_1^2,\quad \beta = I_2 + m_2 l_2^2,\quad \gamma = m_2 L_1 l_2,\quad \delta = I_2 + m_2 l_2^2,\quad
\eta = m_2\, g\, l_2
$$

β = δ porque a haste é fina: inclinada de θ2, ela soma $(I_2 + m_2 l_2^2)\sin^2\theta_2$ à inércia do braço (a inércia em
torno do próprio eixo é desprezível). Até 11/12/2026 o código usava β = m2 l2², 35 % menor; nos ensaios reais o termo
centrífugo medido (regressão) fica em ~0,5 = β/(2δ), não nos 0,37 da fórmula antiga.

Dinâmica (Euler-Lagrange) com torque u no braço e atrito viscoso μ1, μ2:

$$
\begin{bmatrix} \alpha + \beta \sin^2\theta_2 & \gamma\cos\theta_2 \\ \gamma\cos\theta_2 & \delta \end{bmatrix}
\begin{bmatrix} \ddot\theta_1 \\ \ddot\theta_2 \end{bmatrix} =
\begin{bmatrix}
u - \mu_1\dot\theta_1 - \beta\sin(2\theta_2)\,\dot\theta_1\dot\theta_2 + \gamma\sin\theta_2\,\dot\theta_2^2 \\
-\mu_2\dot\theta_2 + \tfrac12\beta\sin(2\theta_2)\,\dot\theta_1^2 + \eta\sin\theta_2
\end{bmatrix}
$$

**Com o motor de passo.** O braço segue a aceleração comandada $a = \ddot\theta_1$, então só a equação do pêndulo
importa:

$$
\ddot\theta_2 = \frac{\eta\sin\theta_2 + \tfrac12\beta\sin(2\theta_2)\,\dot\theta_1^2 - \mu_2\dot\theta_2 -
\gamma\cos\theta_2\; a}{\delta}
$$

Só L1, l2, I2 e μ2 (escalados por m2) precisam ser físicos. I1 e μ1 definem um braço "virtual" que converte o
torque do MPC em aceleração ($\ddot\theta_1 \approx u / (I_1 + m_2 L_1^2)$).

**Forma qLPV.** A dinâmica é escrita como $\dot x = A_c(\rho)\,x + B_c(\rho)\,u$, com 8 parâmetros de escalonamento
$\rho = f_\rho(x)$ (usando $\operatorname{sinc}\theta_2$ para ficar bem definido em θ2 = 0). Em cada estágio do
horizonte, (A, B) vem da discretização com ρ congelado:

| `mpc.discretizacao` | método | custo |
|---|---|---|
| `zoh` (padrão) | `expm` do bloco $h\,[A_c\ B_c;\ 0\ 0]$, exata para o modelo congelado | ~7 produtos 5×5 |
| `rk4` | Taylor de ordem 4 (= um passo de RK4 de sistema linear) | 3 produtos 5×5 |
| `euler` | $I + hA_c$ | nenhum produto |

O código está em [comum/modelo.c](comum/modelo.c).

**Parâmetros identificados** (pêndulo real, [comum/furuta.ini](comum/furuta.ini)):

| | valor | origem |
|---|---|---|
| L1 | 0,0791 m | efetivo, regressão nos ensaios de swing-up (medido: 9,145 cm) |
| m2 | 14,1 g | haste + moeda |
| l2 | 0,1078 m | regressão (medido: 8,5 cm) |
| I2 | 1,9036·10⁻⁵ kg·m² | regressão |
| μ2 | 1,4094·10⁻⁴ N·m·s | regressão (o atrito real é seco; este é o viscoso equivalente) |
| I1, μ1 | 0,005 / 0,001 | braço virtual (artigo) |

`furuta -ident <l2>` refaz a identificação (oscilação livre com o braço travado → I2 e μ2).

## O controlador

NMPC qLPV ([comum/qlpv_mpc.c](comum/qlpv_mpc.c)), com o QP resolvido pelo CHRONOS
([comum/chronos.c](comum/chronos.c)):

1. **Estimador:** dθ2 estimado com o modelo e o θ̈1 comandado. O observador puro do encoder era ruidoso demais.
2. **Compensação do atraso:** prediz o estado 20 ms à frente, porque o comando calculado só vale no próximo período.
3. **Laço dos ρ:** a trajetória prevista define ρ em cada estágio. Com ela, resolve-se um QP, que dá uma trajetória
   nova. Repete até $\lVert\Delta\rho\rVert_\infty < \varepsilon$ ou `l_max` QPs. O QP parte da solução anterior
   (warm start).
4. **Horizonte de passo variável:** Np = 6 estágios cobrindo 0,8 s, com o passo crescendo em reta. Equivale a Np ≈ 40
   uniforme a uma fração do custo.
5. **Custo:** Q nos estados, Rdu na variação de u, peso exponencial ao longo do horizonte e custo terminal DLQR
   no topo.
6. **Restrições:** u e Δu duras; θ1 (curso do braço, vindo do homing) e |dθ| suaves, com folgas L1.

No ESP32 o controlador roda em `float`, com `-O3` e da IRAM. Com a configuração padrão o passo leva em média
~2,8 ms (máximo ~15 ms) dos 20 ms disponíveis. `furuta -bench` mede isso por etapa.

### Comparação com o acados (NLP não linear completo)

Com `mpc.solver = acados` o mesmo problema de otimização é resolvido pelo [acados](https://github.com/acados/acados)
(SQP + HPIPM, Gauss-Newton com Levenberg-Marquardt), com o **modelo não linear completo** no lugar do qLPV: a
equação de Euler-Lagrange de `modelo_ode`, integrada por RK4 em cada estágio, com derivadas exatas (CasADi). Custo,
pesos por estágio, terminal 2P, Δu, folgas L1, passo variável e o resto do controlador (estimador, compensação do
atraso, impulso, trim) são os mesmos; `l_max` vira o número de iterações SQP.

- [comum/acados/gera.py](comum/acados/gera.py) gera o código C do solver (estrutura: N e subpassos do RK4) em
  `comum/acados/gerado/`; os valores vêm do `furuta.ini` em tempo de execução ([comum/mpc_acados.c](comum/mpc_acados.c)).
  O N gerado tem que ser o `mpc.Np`.
- O acados é o submódulo `firmware/extern/acados` (v0.6.0), compilado com BLASFEO/HPIPM no alvo GENERIC (C puro)
  no PC e no ESP32. No ESP32 roda em `double` (o acados não tem `float`), emulado por software.

Preparar (uma vez; precisa de Python 3 e de ~1 GB livre):

```
git submodule update --init firmware/extern/acados
git -C firmware/extern/acados submodule update --init external/blasfeo external/hpipm
cmake -S firmware/extern/acados -B firmware/extern/acados/build -G "MinGW Makefiles" -DBLASFEO_TARGET=GENERIC \
      -DHPIPM_TARGET=GENERIC -DACADOS_WITH_OPENMP=OFF -DBUILD_SHARED_LIBS=OFF -DACADOS_INSTALL_DIR=..
cmake --build firmware/extern/acados/build --target install
python -m venv .venv && .venv/Scripts/pip install -e firmware/extern/acados/interfaces/acados_template
.venv/Scripts/python comum/acados/gera.py --N 6      # o mesmo Np do furuta.ini
cd simulacao && mingw32-make sim_acados.exe
sim_acados.exe furuta.ini saida.csv mpc.solver=acados
```

No firmware, `ini -set mpc.solver=acados` troca o solver (o código gerado entra no build pelo componente
`firmware/components/acados`).

Resultado na simulação (N6, 16 sementes, 15 s): o acados sobe em 9/16, o CHRONOS em 16/16; quando sobe, os dois
capturam em ~0,6 s e equilibram igual (100% no topo, rms θ2 ~2,4°). Resolver o NLP mais exatamente piora (5
iterações SQP: 7/16 não sobem, 10: 8/16, 20: 11/16): com estágios de até 0,25 s o NLP exato tem mínimos locais com o
pêndulo embaixo. Uma análise passo a passo (`analise_planos.c`, apagado em 12/12/2026; está no histórico do git) mostrou que o plano do CHRONOS, avaliado no modelo exato, é
mais caro que o do acados e passaria do topo (o qLPV superestima a subida), mas é esse plano agressivo, corrigido pela
realimentação, que injeta energia. Com estágios mais curtos (N12 ou mais) o acados sobe 8/8.

## Hardware

| | |
|---|---|
| Microcontrolador | ESP32-S3 N16R8 (16 MB flash, 8 MB PSRAM), USB nativa para o PC |
| Motor | de passo, 200 passos/volta, micropasso 16, direto no braço |
| Driver | DRV8825 (STEP/DIR, nENABLE, nFAULT, M0-M2) |
| Encoder do pêndulo | AS5600 (I2C, 12 bits) |
| Fins de curso | uma chave em cada lado do braço (homing e proteção) |

Pinos em [firmware/components/furuta/config.h](firmware/components/furuta/config.h). **Os pinos do S3 ainda são
provisórios.** Para testar a placa montada use `pinos -entradas`, `pinos -i2c` e `pinos -motor`.

| Sinal | GPIO | | Sinal | GPIO |
|---|---|---|---|---|
| STEP | 4 | | M0 / M1 / M2 | 15 / 16 / 17 |
| DIR | 5 | | FIM_NEG / FIM_POS | 10 / 11 |
| nENABLE | 6 | | SDA / SCL | 8 / 9 |
| nFAULT | 7 | | | |

## Clonar e compilar

A comunicação com o TraceView é a [TraceKit](https://github.com/AlisonTristao/TraceKit), submódulo git em
`firmware/components/TraceKit`, fixado no commit testado com este firmware. Ela traz o
[BTP](https://github.com/AlisonTristao/BTP) e o [TinyShell](https://github.com/AlisonTristao/TinyShell) pelo IDF
Component Manager (tags fixas, baixadas no primeiro build):

```
git clone --recursive https://github.com/AlisonTristao/furuta_pendulum_with_chronos.git
```

Se você já clonou sem `--recursive`, rode `git submodule update --init`. Rode de novo depois de um `git pull` que
mude os submódulos.

> No Windows, clone numa pasta de caminho curto (ex. `C:\git`). O ESP-IDF estoura o limite de 260 caracteres de
> caminho ao copiar o tinyusb.

### Firmware

Requer o [PlatformIO](https://platformio.org/) (CLI ou extensão do VS Code). Ele baixa sozinho a plataforma
`espressif32 @ 7.0.1` (ESP-IDF 6.0.1) e as dependências fixadas no `dependencies.lock`.

```
cd firmware
pio run                 # compila
pio run -t upload       # grava
```

**Para gravar**, segure BOOT, aperte RESET e solte BOOT: a placa entra no modo de gravação. Depois de gravar, o
esptool reinicia o chip pelo watchdog e o firmware sobe sozinho. Sem os botões: com o firmware rodando e o TraceView
fechado, o `pio run -t upload` manda `btp -bootloader` (TraceKit) pela porta **furuta** e a placa reinicia no modo de
gravação da ROM por 30 s. O mesmo comando pode ser dado no terminal do TraceView.

O ambiente `esp32s3_debug` (`pio run -e esp32s3_debug -t upload`) mostra os logs do boot no USB-Serial-JTAG antes
de a USB passar para a TraceKit, com o relatório de inicialização dela (`debug_log`).

A flash usa a tabela da TraceKit para 16 MB (`partitions.csv`): app, **recovery** (atualização pelo Wi-Fi, gravado
junto pelo `pio run -t upload` na primeira vez) e LittleFS (`pio run -t uploadfs` grava a pasta `data/`).

### Pelo Wi-Fi (link TCP)

A placa sobe na Serial. O TCP é cifrado, então precisa de uma chave (`data/furuta.key`, fora do git):

```
cd firmware
python components/TraceKit/tools/provision_key.py data/furuta.key   # pede as senhas E e L
pio run -t uploadfs                                                  # data/ -> LittleFS (apaga redes salvas)
```

No primeiro boot a chave vai para o NVS (o arquivo vira `furuta.key.imported`). No TraceView, configure a mesma
senha E no dispositivo. Depois, pela Serial:

1. adicione a rede no painel TraceKit do TraceView (Wi-Fi) ou com `btp -wifi_add <ssid>, <senha>`;
2. `btp -link_set tcp` e `btp -reboot`: a placa aparece como **furuta.local** (porta 44300).

Para voltar: `btp -link_set serial` e `btp -reboot`. Se o Wi-Fi salvo não conectar, ligue a placa com o **fim de
curso negativo apertado**: ela sobe na Serial. Com o TCP ativo, `btp -recovery` (ou *File → Upload Firmware* no
TraceView) atualiza o firmware pelo Wi-Fi.

## Operação pelo TraceView

1. Instale o [TraceView](https://github.com/AlisonTristao/TraceView/releases).
2. Conecte a placa pela USB nativa e conecte no dispositivo serial **furuta**.
3. No terminal, `help` lista todos os comandos.

| Comando | O que faz |
|---|---|
| `furuta -home` | homing pelos fins de curso (liga o driver, mede o curso e define o limite de software) |
| `furuta -origem` | θ1 = 0 na posição atual, sem homing (limite ±0,5 rad) |
| `furuta -zera` | pêndulo parado embaixo: θ2 = π |
| `furuta -start` | ensaio com controle: impulso inicial, swing-up e equilíbrio |
| `furuta -dry` | a seco: calcula o controle com os sensores, sem mover o motor |
| `furuta -stop` | para o ensaio |
| `furuta -sim` | ensaio simulado em tempo real, com telemetria, contra a planta calibrada (não usa o motor) |
| `furuta -bench` | tempo do MPC por etapa, com planta simulada (não usa o motor) |
| `furuta -ident <l2>` | identificação por oscilação livre → I2, μ2 |
| `furuta -status` / `-driver <0\|1>` | estado da malha / liga ou desliga o DRV8825 |
| `ini -set secao.chave=valor` | muda a configuração até o próximo boot (listas com espaço: `ini -set mpc.Q=10 100 5 1`) |
| `ini -show` / `ini -reset` | configuração em uso / volta ao `furuta.ini` embutido |
| `pinos -entradas` / `-i2c` / `-motor` | teste de bancada |
| `btp -bootloader` | modo de gravação da ROM por 30 s, sem os botões (os comandos `btp` e `cfg` são da TraceKit) |
| `btp -link_set <serial\|tcp>` / `btp -wifi_add` | link do próximo boot / redes Wi-Fi (ver [Pelo Wi-Fi](#pelo-wi-fi-link-tcp)) |

Sequência típica: `furuta -home`, depois `furuta -dry` para conferir os sinais, depois `furuta -start`.

`-home`, `-auto`, `-lote`, `-inclina`, `-calibra` e `-ident` são **operações** (`operacao.c`: uma máquina de estados
numa tarefa própria). O comando volta na hora com "iniciado", o andamento e o resultado saem no painel de logs, e o
terminal fica livre: `furuta -stop` interrompe qualquer uma (desliga o driver se o braço se mexia), `furuta -status` e
o tópico `maquina` mostram em que etapa ela está. Uma segunda operação, ou `-start`/`-driver`/`ini -set`, é recusada
enquanto outra roda.

**Tópicos** para plotar (cada campo declara a faixa do eixo: os limites do sistema com 20% de folga, ex. θ1 ±2,16 rad, θ2 ±3,77 rad, a ±360 rad/s²):

| Tópico | Taxa | Campos |
|---|---|---|
| `controle` | a cada período do MPC (ensaio) | t, θ1, θ2 (0 = topo), dθ1, dθ2, u, a, n_qp, n_it, t_calc, estouros |
| `sensores` | 50 Hz | θ1, θ2, θ2_topo (0 = topo), dθ1, dθ2 |
| `maquina` | 2 Hz (texto) | estado da malha, fase do ensaio, chaves, nFAULT, encoder |

### Testar sem o pêndulo: furuta -sim

`furuta -sim` roda um ensaio completo dentro da ESP, em tempo real (um passo a cada Ts), com o mesmo controlador e o
mesmo orçamento de tempo do `furuta -start`. A planta é a do simulador do PC ([comum/planta.c](comum/planta.c), seção
`[sim]` do `furuta.ini`): encoder de 12 bits, θ1 em passos inteiros, saturações da malha de 1 kHz e
atraso de um período. O atrito seco do pêndulo vem desligado na ESP (com ele o equilíbrio fica num ciclo limite de
~±0,24 rad no braço, como no real); `ini -set sim.tc2=2e-4` liga. Os tópicos `controle` e `sensores` mostram a simulação como se fosse o pêndulo real; o motor
não se mexe. Para outro ensaio, mude a semente: `ini -set sim.semente=3`. No fim sai um resumo: tempo de subida,
fração no topo, tempo do MPC e da planta e estouros.

### Comparar métodos com o bench

```
furuta -bench
ini -set mpc.discretizacao=rk4
furuta -bench
ini -set mpc.Np=8
furuta -bench
```

Cada execução imprime uma tabela com o tempo médio, o máximo e a fração do passo em cada etapa: estimador,
compensação, warm start, predição, rollout, QP (e as etapas internas do CHRONOS) e atualização dos ρ.

## Configuração (furuta.ini)

[comum/furuta.ini](comum/furuta.ini) é a fonte única da configuração. Ele é **embutido no firmware** na compilação e é
lido pelo simulador. Cada chave tem um comentário com a origem do valor e os testes que a justificam.

- `[fisico]`: parâmetros do pêndulo.
- `[mpc]`: horizonte, pesos, restrições, discretização, laço dos ρ.
- `[ensaio]`: Ts, duração, modo (swing-up ou só equilíbrio), impulso inicial, estimador, compensação do atraso.
- `[sim]`: só o simulador (planta calibrada nos ensaios reais, atrito seco, ruído, atraso).

A simulação do artigo CHRONOS (LPVS27) roda no MATLAB (ver [Resultados](#resultados)). O problema do artigo no
simulador em C está em `CUSTO`/`PLANTA` de [simulacao/compara.py](simulacao/compara.py).

## Simulador no PC

Requer gcc e make (MinGW-w64 no Windows: `mingw32-make`).

```
cd simulacao
make                                        # sim.exe (double) e sim_f.exe (float, como no ESP32)
./sim.exe furuta.ini saida.csv              # malha fechada com o controlador do firmware
./sim.exe furuta.ini saida.csv mpc.Np=8     # sobrescreve chaves na linha de comando
```

Com `ensaio.embarcado = 1`, o simulador reproduz o firmware (atraso fixo de um período, mesmo `controlador.c`). A
simulação é sensível às condições iniciais: compare configurações com várias sementes (`sim.semente`, como no
[simulacao/compara.py](simulacao/compara.py)). [ensaio_real/graficos.py](ensaio_real/graficos.py) plota um CSV. [ensaio_real/regressao.py](ensaio_real/regressao.py)
ajusta os parâmetros físicos a partir de ensaios reais.

## Organização do código

```
comum/                 controlador em C99, compartilhado PC/firmware
  modelo.c             dinâmica, ρ, discretização (zoh/rk4/euler)
  chronos.c            CHRONOS: QP por ponto interior, perfil por etapa
  qlpv_mpc.c           NMPC: laço dos ρ, horizonte variável, terminal DLQR
  estimador.c          estimador de dθ2
  controlador.c        um passo do controle: estimador + compensação + MPC
  config.c             leitura do .ini
  furuta.ini           configuração (embutida no firmware, lida pelo PC)
  acados/              gera.py + código gerado do acados (o do firmware)
simulacao/             CHRONOS x acados com o mesmo custo (sim.c, compara.py, mede_heap.c)
  acados_N40/          acados gerado com N40 uniforme (gera.py --N 40)
ensaio_real/           pêndulo real pelo PC: ext_ctl.c, ensaio_ext.py, baixa_ensaio.py, figuras, regressão
ensaios/               .mat dos ensaios reais
artigo_figuras/        figuras e dados do artigo CHRONOS (LPVS27); simulação MATLAB (SIMULACAO_MATLAB.md)
firmware/
  src/main.cpp         a camada TraceKit: comandos, tópicos, ligação com o TraceView
  components/furuta/   núcleo em C: malha de 1 kHz, motor, encoder, homing, ensaio, bench, ident, operações
  components/mpc/      compila comum/ para o ESP32 (float, -O3, IRAM)
  components/TraceKit/ submódulo TraceKit (comunicação com o TraceView)
  extern/acados        submódulo acados
```

O núcleo em C não conhece a TraceKit: imprime por `saida.c`, e o `main.cpp` liga essa saída ao terminal do TraceView.
Para mexer na comunicação, só se edita o `main.cpp`. Para mexer no controle, só `comum/` e `components/furuta/`.

## Resultados

### Simulação do artigo CHRONOS (LPVS27), Seç. 4

Refeita em 14/12/2026 no MATLAB R2026b (CHRONOS gerado pelo MATLAB Coder e executado como MEX, acados v0.6.0 com
AVX2), com o modelo do artigo atual: β = J2 + m2 l2² e μ2 = 1,16e-4 no NMPC e na planta. O μ2 vem do ajuste do
multisseno refeito com o β novo (J2 = 2,624e-5, μ2 = 1,162e-4, fit de 91,7 % na validação). Cada controlador roda
num processo do MATLAB só dele (rodar todos juntos atrapalhava o tempo de cálculo). São 16 sementes de 15 s, num
i5-13400F.

| | Equilibram | Subida [s] mediana (mín–máx) | t̄c / p99 / máx [ms] |
|---|---|---|---|
| CHRONOS frozen | 1/16 | 1,50 | 1,28 / 1,94 / 2,86 |
| CHRONOS warm-start | 16/16 | 0,70 (0,66–1,22) | 0,22 / 1,67 / 2,23 |
| CHRONOS Taylor | 16/16 | 2,50 (0,96–6,68) | 0,38 / 1,65 / 3,33 |
| CHRONOS iterativo | 16/16 | 0,62 (0,62–0,64) | 0,34 / 6,28 / 8,24 |
| acados RTI | 16/16 | 0,90 (0,90–0,90) | 0,55 / 0,93 / 2,28 |
| acados SQP5 | 16/16 | 0,76 (0,76–0,76) | 2,41 / 3,71 / 6,16 |

Nenhuma amostra passou de Ts = 20 ms. Tabela completa, o que muda no artigo e como refazer:
[artigo_figuras/SIMULACAO_MATLAB.md](artigo_figuras/SIMULACAO_MATLAB.md). Dados brutos em
[artigo_figuras/dados/brutos_simulacao/](artigo_figuras/dados/brutos_simulacao/) e figs. 5 a 8 em
[artigo_figuras/out/](artigo_figuras/out/).

![Simulação: CHRONOS x acados](artigo_figuras/out/sim_chronos_acados_states.png)

### Ensaios reais e figuras

- Figuras e dados do artigo: [artigo_figuras/](artigo_figuras/) (ver o `LEIAME.md`).
- Ensaios reais de 11/12/2026 (modelo do `furuta -excita`, β = I2 + m2 l2²): [ensaio_real/resultados/](ensaio_real/resultados/)
  (`2026-12-11_*`). Com o modelo novo, 95% e 97% do tempo no topo, sem quedas.

## Pendências

1. Ensaios reais na bancada com o modelo do artigo atual (β novo, μ2 do multisseno); o `furuta.ini` entra no
   firmware na compilação, então é preciso gravar a ESP32 de novo antes dos ensaios embarcados.
2. Levar a simulação nova ao artigo: tabelas 2 e 3, figs. 5 a 8, texto da Seç. 4, a frase do hardware e os
   valores do ajuste na Seç. 3.3. A fig. 4 ainda é a do ajuste antigo. Lista em [CHECKLIST_ARTIGO.md](CHECKLIST_ARTIGO.md).
3. Mesmo tratamento das restrições `a_max`/`tau_max` nos dois solvers (duras no CHRONOS em C, suaves no acados).

## Armadilhas já conhecidas

- A sintonia feita só em simulação falhou 3 vezes no pêndulo real (o motor de passo perde passos): validar sempre no real.
- Os `.exe` são gerados pelo `make`; não são fonte.
