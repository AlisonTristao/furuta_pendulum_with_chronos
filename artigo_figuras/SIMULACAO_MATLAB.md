# Simulação do artigo (Seç. 4, figs. 5 a 8) no MATLAB

Refeita em 14/12/2026 (3ª versão, à noite: a mesma configuração do pêndulo real, simulação e planta "redondas").
Os dados estão em `dados/` (figs. 5 a 8) e `dados/brutos_simulacao/` (tudo), e as figuras em `out/`.

## O que foi feito

- **Código:** [furuta-chronos-acados](https://github.com/viniciusmorenosanches/furuta-chronos-acados) no commit
  `b377183`, com o patch `matlab/furuta-chronos-acados_b377183.patch`. O patch não foi enviado ao repositório do
  Vinícius; aplique com `git apply`. Ele faz o seguinte:
  - β = J2 + m2 l2², como na Seç. 2 do artigo (`model/furuta_lumped.m` e o ajuste em `make_validation_figure.m`);
  - parâmetros, sintonia e impulso iguais aos do ESP32 em `config/furuta_config.m` (abaixo); a planta herda o μ2;
  - `run_separately.m`: um processo do MATLAB por controlador. Rodar todos na mesma sessão atrapalhava o tempo de
    cálculo;
  - `compare_chronos_acados.m`: com `FURUTA_LOAD_RUNS=1`, faz as tabelas e as figuras com os resultados separados.
- **Valores comuns à simulação e ao pêndulo real (`comum/furuta.ini`, 14/12):**
  - L1 = 0,07148 (efetivo do `furuta -excita` de 11/12; medido 0,073), m2 = 0,0133, l2 = 0,084;
  - **J2 = 2,750e-5 e μ2 = 1,113e-4**: média de 5 oscilações livres (`furuta -ident 0.084`,
    `ensaios/2026-12-14_ident.md`);
  - Q = diag(10, 100, 10, 1), R_Δ = 750 (o texto da Seç. 4). O R_Δ pesa Δu = u_k − u_{k−1} (u_{−1} = o u aplicado);
    a variável de decisão é o u absoluto (não é a forma incremental com Δu como entrada);
  - impulso inicial 50 rad/s² por 300 ms (+a e depois −a). No real, com esta sintonia, 15/300, 50/200 e 80/200 não
    serviram; 50/300 subiu em 0,74 s e ficou 97 % no topo, 0 quedas
    (`ensaios/2026-12-14_213401_embarcado_etapaA_Q10-100-10-1_R750_imp50-300.mat`).
- **Resto da configuração da Seç. 4:** N = 40, Ts = 20 ms (passo uniforme), |u| ≤ 2,5, |θ1| ≤ 1,46, |dθ| ≤ 25,
  a_max = 300 e τ_max = 0,41 suaves. Planta com os mesmos parâmetros do NMPC, sem atrito seco. 15 s, degrau de 45° em
  7,5 s, θ2(0) = π ± 0,05 rad, 16 sementes. Diferente do ESP32: a placa roda N6 com passo variável (0,8 s) e peso
  exponencial 1,5, sem a_max/τ_max, e |θ1| ≤ 1,25 (homing de 14/12).
- **Máquina:** Intel Core i5-13400F, 32 GB, Windows 11 Pro, MATLAB R2026b Update 3, MinGW-w64 GCC 16.2 (WinLibs),
  `-O3 -march=native`, acados v0.6.0 com BLASFEO X64_INTEL_HASWELL (AVX2), CasADi 3.7.0.

## Resultados (16 sementes)

| | Equilibram | Subida [s] mediana (mín–máx) | No topo [%] | RMS θ2 [°] | t̄c / mediana / p99 / máx [ms] | Iter. externas / internas |
|---|---|---|---|---|---|---|
| CHRONOS frozen | 5/16 | 6,12 (2,90–9,00) | 9 | 3,08 | 1,16 / 1,45 / 1,93 / 5,95 | 1 / 76,9 |
| CHRONOS warm-start | 16/16 | 0,66 (0,64–0,68) | 100 | 0,15 | 0,20 / 0,16 / 1,56 / 1,99 | 1 / 14,4 |
| CHRONOS Taylor | 16/16 | 2,06 (0,68–7,20) | 100 | 0,18 | 0,35 / 0,16 / 1,58 / 5,38 | 1 / 24,8 |
| CHRONOS iterativo | 16/16 | 0,64 (0,64–0,64) | 100 | 0,15 | 0,29 / 0,16 / 5,42 / 7,08 | 1,16 / 21,0 |
| acados RTI | 16/16 | 0,92 (0,92–0,92) | 100 | 0,15 | 0,52 / 0,48 / 1,15 / 2,99 | 1 / 10,6 |
| acados SQP5 | 16/16 | 0,74 (0,74–0,74) | 100 | 0,15 | 2,45 / 2,37 / 5,11 / 6,86 | 4,98 / 50,9 |

Nenhuma amostra passou de Ts. Rodada representativa das figuras: semente 3.

Versões anteriores (mesmo dia, em ordem): (1) sintonia do artigo, L1 0,073, J2 3,30e-5, μ2 1,16e-4, impulso 15/300:
frozen 1/16, warm-start 0,70 s, Taylor 2,50, iterativo 0,62, RTI 0,90, SQP5 0,76; (2) só J2 2,75e-5 e μ2 1,113e-4:
praticamente o mesmo; (3) parâmetros e sintonia antiga do ESP32 (Q 10,500,5,1, R_Δ 1600): frozen 4/16, os outros
sobem em ~0,62 s (descartada).

O que muda em relação ao artigo submetido (o texto da Seç. 4 precisa dos parâmetros e do impulso acima):

- o frozen equilibra 5/16, como no artigo, mas sobe devagar (mediana 6,1 s) e cai muito;
- o iterativo continua o mais rápido e repetível, mas sobe em 0,64 s, não 1,52 s;
- o acados RTI não passa mais do topo (0,92 s em todas as sementes), então a frase sobre as voltas a mais tem de sair;
- o Taylor fica mais lento e espalhado que o warm-start;
- o RMS no topo é ~0,15° nos que equilibram, porque a planta é igual ao modelo e não tem ruído;
- o CHRONOS é ~2,6× (warm-start) e ~1,8× (iterativo) mais rápido que o RTI na média, e 7 a 12× mais rápido que o
  SQP. No p99, o iterativo (5,4 ms) fica acima do RTI (1,2 ms);
- a frase do hardware (Core 7 240H) passa a ser a do PC acima.

## Como refazer

1. Clonar o código e as dependências (README do furuta-chronos-acados), no commit fixo, e aplicar o patch:

       git clone https://github.com/viniciusmorenosanches/furuta-chronos-acados
       git -C furuta-chronos-acados checkout b377183
       git -C furuta-chronos-acados apply <este repo>/artigo_figuras/matlab/furuta-chronos-acados_b377183.patch

2. MATLAB R2026b com MATLAB Coder e Control System Toolbox. Para o `mex`, o MinGW-w64 do WinLibs funciona
   (o MATLAB avisa que a versão não é a oficial): `MW_MINGW64_LOC` apontando para a pasta `mingw64`. No MATLAB,
   `setup_furuta; install_acados` (compila o acados com o CMake do WinLibs e baixa o CasADi).
3. Com o PC parado, rodar no Git Bash `VINI=<clone> bash artigo_figuras/matlab/bateria_separada.sh`, que faz o
   codegen, roda os 6 controladores (cada um num processo), junta os resultados e faz as tabelas e as figuras.
   Leva ~5 min.
4. Exportar e plotar (no MATLAB, depois no Python):

       exporta_dados_artigo('<clone>', '<este repo>/artigo_figuras/dados')
       .venv\Scripts\python.exe artigo_figuras\figuras_artigo.py sim

O ajuste do multisseno é o `make_validation_figure` (só os dados gravados; não precisa do acados).
