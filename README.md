# Pêndulo de Furuta com CHRONOS

Swing-up e equilíbrio de um pêndulo de Furuta real com um **NMPC qLPV** resolvido pelo
[CHRONOS](https://github.com/arielmb94/CHRONOS-MPC) (ponto interior), reescrito em C e rodando embarcado num
**ESP32-S3**. O mesmo código do controlador roda no simulador do PC e no firmware. É a bancada e o código do artigo
*Real-time Nonlinear MPC using CHRONOS: A Low-cost Furuta Pendulum Experimental Benchmark* (LPVS27); o que foi feito
está resumido em [O trabalho do artigo](#o-trabalho-do-artigo-lpvs27).

A operação é pelo [TraceView](https://github.com/AlisonTristao/TraceView): comandos num terminal e gráficos ao vivo,
pelo protocolo BTP numa única USB.

![Campanha real de 14/12/2026: ESP32 x CHRONOS no PC x acados no PC](artigo_figuras/out/exp_states.png)

---

## Conteúdo

- [O trabalho do artigo (LPVS27)](#o-trabalho-do-artigo-lpvs27)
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

## O trabalho do artigo (LPVS27)

**A pergunta.** Um NMPC precisa resolver um problema não linear a cada amostra, o que pesa num microcontrolador.
Escrevendo a dinâmica do pêndulo na forma qLPV, $x^+ = A(\rho)\,x + B(\rho)\,u$, com 8 parâmetros de
escalonamento ρ (exata, sem linearizar), e estimando a trajetória futura de ρ, cada amostra vira um QP. O CHRONOS
resolve esse QP com um ponto interior log-barrier de barreira fixa e recursão de Riccati: o custo cresce linearmente
com o horizonte e não há alocação dinâmica. O trabalho foi mostrar, na simulação e numa bancada real, que essa
abordagem simples compete com o [acados](https://github.com/acados/acados) (SQP sobre o modelo não linear, o
estado da arte) e cabe num ESP32.

**O que foi construído e feito:**

1. **Uma bancada de baixo custo** (~R$ 216, ~US$ 40): base de madeira, quatro peças impressas em PETG, motor de
   passo NEMA 17 com DRV8825, encoder magnético AS5600 e uma placa ESP32-S3. Os fins de curso limitam o braço a
   ~180°, então o encoder dispensa anel coletor.
2. **Motor de passo no lugar do motor CC.** O motor de passo impõe a aceleração do braço, não um torque. O NMPC
   continua com o modelo de torque e calcula um torque *virtual*; o firmware o converte em aceleração pelo próprio
   modelo (é uma linearização por realimentação parcial feita pelo driver). Assim I1 e μ1 viram parâmetros de
   projeto, e só L1, m2, l2, J2 e μ2 precisam ser identificados. Os limites reais do motor (aceleração e torque)
   entram no QP como restrições de saída, também na forma qLPV.
3. **Identificação do pêndulo** com medidas diretas e oscilação livre (`furuta -ident`), validada num ensaio com
   multisseno no braço: o modelo reproduz o θ2 medido com fit de 95 % (fig. 4).
4. **O CHRONOS reescrito em C** (~1,2 mil linhas, só a biblioteca padrão, `float` ou `double`), conferido contra o
   original em MATLAB. O mesmo código roda no firmware e no PC. O acados não coube na placa: só criar o solver pede
   177 kB contíguos de SRAM, e o maior bloco livre tem 164 kB.
5. **Simulação** (MATLAB, código gerado pelo Coder, N = 40, 16 sementes): comparação de quatro jeitos de estimar
   a trajetória de ρ e do CHRONOS com o acados, com o mesmo custo e as mesmas restrições. O ρ congelado não sobe; o
   iterativo é o mais rápido e repetível (0,64 s). Na média o CHRONOS calcula o controle 1,8 a 2,6 vezes mais
   rápido que o acados RTI e até 12 vezes mais rápido que o SQP; no pior caso, durante a subida, o iterativo fica
   acima do RTI. Nenhum passa de Ts = 20 ms.
6. **Campanha real** (14/12/2026): quatro configurações, 10 rodadas intercaladas de cada (swing-up, equilíbrio e
   degrau de 45° no braço). Embarcado no ESP32 (N = 6 com passo variável, o que cabe na placa), o CHRONOS sobe o
   pêndulo em 0,80 s (mediana), equilibra 10/10 e calcula em 9,7 ms em média, sem nenhum estouro de 20 ms. No
   problema N = 40, com o controlador rodando no PC e a placa no laço, o CHRONOS sobe em 0,68 s e sem passar do topo
   em 10/10; o acados RTI passa do topo em todas e só equilibra em 1,97 s, e o seu pior tempo (21,1 ms) é maior que
   o do CHRONOS (15,6 ms). Depois de equilibrados, todos seguram o pêndulo igualmente bem.

**Limitações vistas:** a subida mais rápida usa quase todo o curso do braço, então em algumas rodadas de N = 6 o
pêndulo precisou de mais uma passada; e sem ação integral o braço para entre 80 e 112 % do degrau.

Vídeo dos ensaios: <https://youtu.be/_iGiElRxhYE>. Números completos em [Resultados](#resultados).

| Parte do trabalho | Onde está |
|---|---|
| Modelo qLPV, ρ, discretização | [comum/modelo.c](comum/modelo.c) |
| CHRONOS em C e o NMPC (laço dos ρ) | [comum/chronos.c](comum/chronos.c), [comum/qlpv_mpc.c](comum/qlpv_mpc.c) |
| acados com o mesmo problema | [comum/mpc_acados.c](comum/mpc_acados.c), [comum/acados/](comum/acados/) |
| Firmware (malha de 1 kHz, torque virtual → aceleração) | [firmware/](firmware/) |
| Parâmetros e sintonia usados no artigo | [comum/furuta.ini](comum/furuta.ini) |
| Simulação da Seç. 4 (MATLAB) | [artigo_figuras/SIMULACAO_MATLAB.md](artigo_figuras/SIMULACAO_MATLAB.md) |
| Campanha real da Seç. 5 (scripts e dados) | [ensaio_real/campanha/](ensaio_real/campanha/), [ensaios/campanha/](ensaios/campanha/) |
| Figuras 4 a 10 | [artigo_figuras/](artigo_figuras/) |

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
| L1 | 0,07148 m | efetivo, `furuta -excita` de 11/12/2026 (medido: 73 mm) |
| m2 | 13,3 g | haste com porca (peças de 01/12) |
| l2 | 0,084 m | medido |
| I2 (J2) | 2,750·10⁻⁵ kg·m² | média de 5 `furuta -ident 0.084` (14/12, [ensaios/2026-12-14_ident.md](ensaios/2026-12-14_ident.md)) |
| μ2 | 1,113·10⁻⁴ N·m·s | idem (o atrito real tem parte seca, Tc ~1e-4; este é o viscoso equivalente) |
| I1, μ1 | 0,005 / 0,001 | braço virtual (artigo) |

São os mesmos valores na simulação do artigo e no pêndulo real. `furuta -ident <l2>` refaz a identificação
(oscilação livre com o braço travado → I2 e μ2).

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

No ESP32 o controlador roda em `float`, com `-O3` e da IRAM. Com a configuração padrão (Q 10,100,10,1, RΔ 750) o
passo levou em média 9,7 ms (p99 16,9 ms, máximo 18,0 ms) dos 20 ms disponíveis na campanha de 14/12/2026, sem
nenhum estouro. `furuta -bench` mede isso por etapa.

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

O artigo CHRONOS (LPVS27) foi fechado em 15/12/2026 com a simulação e a campanha real abaixo, as duas com os
mesmos parâmetros do pêndulo (tabela em [Modelo do pêndulo](#modelo-do-pêndulo)) e a mesma sintonia:
Q = diag(10, 100, 10, 1), RΔ = 750, impulso inicial 50 rad/s² por 300 ms.

### Simulação do artigo, Seç. 4 (figs. 5 a 8)

Refeita em 14/12/2026 no MATLAB R2026b (CHRONOS gerado pelo MATLAB Coder e executado como MEX, acados v0.6.0 com
AVX2), com β = J2 + m2 l2² e o mesmo μ2 no NMPC e na planta. N = 40, Ts = 20 ms, 16 sementes de 15 s, cada
controlador num processo do MATLAB só dele (rodar todos juntos atrapalhava o tempo de cálculo), num i5-13400F.

| | Equilibram | Subida [s] mediana (mín–máx) | t̄c / p99 / máx [ms] |
|---|---|---|---|
| CHRONOS frozen | 5/16 | 6,12 (2,90–9,00) | 1,16 / 1,93 / 5,95 |
| CHRONOS warm-start | 16/16 | 0,66 (0,64–0,68) | 0,20 / 1,56 / 1,99 |
| CHRONOS Taylor | 16/16 | 2,06 (0,68–7,20) | 0,35 / 1,58 / 5,38 |
| CHRONOS iterativo | 16/16 | 0,64 (0,64–0,64) | 0,29 / 5,42 / 7,08 |
| acados RTI | 16/16 | 0,92 (0,92–0,92) | 0,52 / 1,15 / 2,99 |
| acados SQP5 | 16/16 | 0,74 (0,74–0,74) | 2,45 / 5,11 / 6,86 |

Nenhuma amostra passou de Ts. Tabela completa, versões anteriores e como refazer:
[artigo_figuras/SIMULACAO_MATLAB.md](artigo_figuras/SIMULACAO_MATLAB.md). Dados brutos em
[artigo_figuras/dados/brutos_simulacao/](artigo_figuras/dados/brutos_simulacao/).

![Simulação: CHRONOS x acados](artigo_figuras/out/sim_chronos_acados_states.png)

### Campanha real, Seç. 5 (figs. 9 e 10)

14/12/2026, 10 rodadas de 15 s por braço, com degrau de 45° em θ1 na metade
([ensaios/campanha/2026-12-14/](ensaios/campanha/2026-12-14/); 3 ensaios descartados em `excluidos/`, com o motivo).
O ESP32 roda N6 com passo variável (0,8 s); no PC, o CHRONOS N40 usa `mpc.max_iter = 100`, como na simulação.

| | Equilibram | Subida [s] mediana (mín–máx) | No topo | RMS θ2 | t̄c / p99 / máx [ms] |
|---|---|---|---|---|---|
| CHRONOS ESP32, N6 | 10/10 | 0,80 (0,68–3,64) | 100 % | 0,73° | 9,67 / 16,9 / 18,0 |
| CHRONOS PC, N6 | 10/10 | 0,71 (0,68–1,74) | 100 % | 0,93° | 0,41 / 1,3 / 2,0 |
| CHRONOS PC, N40 | 10/10 | 0,68 (0,66–0,70) | 100 % | 0,77° | 4,25 / 11,3 / 15,6 |
| acados RTI PC, N40 | 10/10 | 1,97 (1,88–2,26) | 94 % | 1,66° | 3,02 / 6,9 / 21,1 |

`ensaio_real/campanha/resumo_campanha.py` refaz a tabela. A bancada de tempo do ESP32 está em
`ensaios/campanha/bench_2026-12-14.txt` e o multisseno da fig. 4 (fit de 95 %) em
`ensaios/campanha/validation_2026-12-14/`. Os scripts da campanha (`run_campaign.py`, `run_validation.py`,
`bench_esp32.py`) estão em [ensaio_real/campanha/](ensaio_real/campanha/).

![Tempo de cálculo na campanha real](artigo_figuras/out/exp_timing.png)

### Figuras e outros ensaios

- Figuras e dados do artigo (figs. 4 a 10, PDFs que vão para o Overleaf): [artigo_figuras/](artigo_figuras/) (ver o
  `LEIAME.md`).
- Ensaios reais de 11/12/2026 (modelo do `furuta -excita`): [ensaio_real/resultados/](ensaio_real/resultados/)
  (`2026-12-11_*`).

## Pendências

1. Mesmo tratamento das restrições `a_max`/`tau_max` nos dois solvers (duras no CHRONOS em C, suaves no acados).
2. Os pinos do ESP32-S3 em `config.h` ainda são provisórios.

## Armadilhas já conhecidas

- A sintonia feita só em simulação falhou 3 vezes no pêndulo real (o motor de passo perde passos): validar sempre no real.
- Os `.exe` são gerados pelo `make`; não são fonte.
