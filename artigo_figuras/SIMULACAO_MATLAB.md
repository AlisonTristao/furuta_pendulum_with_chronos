# Simulação do artigo (Seç. 4, figs. 5 a 8) no MATLAB

Refeita em 14/12/2026. Os dados estão em `dados/` (figs. 5 a 8) e `dados/brutos_simulacao/` (tudo), e as figuras
em `out/`.

## O que foi feito

- **Código:** [furuta-chronos-acados](https://github.com/viniciusmorenosanches/furuta-chronos-acados) no commit
  `b377183`, com o patch `matlab/furuta-chronos-acados_b377183.patch`. O patch não foi enviado ao repositório do
  Vinícius; aplique com `git apply`. Ele faz o seguinte:
  - β = J2 + m2 l2², como na Seç. 2 do artigo (`model/furuta_lumped.m` e o ajuste em `make_validation_figure.m`);
  - μ2 = 1,16e-4 no NMPC, e a planta herda o mesmo valor (`config/furuta_config.m`);
  - `run_separately.m`: um processo do MATLAB por controlador. Rodar todos na mesma sessão atrapalhava o tempo de
    cálculo;
  - `compare_chronos_acados.m`: com `FURUTA_LOAD_RUNS=1`, faz as tabelas e as figuras com os resultados separados.
- **Ajuste do multisseno refeito com o β novo** (`make_validation_figure`, rodadas 1 e 2; a 3 valida):
  J2 = 2,624e-5 kg·m², **μ2 = 1,162e-4 N·m·s/rad**, fit de 91,7 % na validação. Com o β antigo eram 2,91e-5,
  1,17e-4 e 92 %. O NMPC usa o J2 = 3,30e-5 da oscilação livre, que não depende do β, e o μ2 do multisseno.
- **Configuração:** a do texto do artigo (Seç. 4). N = 40, Ts = 20 ms, Q = diag(10, 100, 10, 1), R_Δ = 750,
  |u| ≤ 2,5, |θ1| ≤ 1,46, |dθ| ≤ 25, a_max = 300 e τ_max = 0,41 suaves. Planta com os mesmos parâmetros do NMPC,
  sem atrito seco. 15 s, degrau de 45° em 7,5 s, θ2(0) = π ± 0,05 rad, 16 sementes.
- **Máquina:** Intel Core i5-13400F, 32 GB, Windows 11 Pro, MATLAB R2026b Update 3, MinGW-w64 GCC 16.2 (WinLibs),
  `-O3 -march=native`, acados v0.6.0 com BLASFEO X64_INTEL_HASWELL (AVX2), CasADi 3.7.0.

## Resultados (16 sementes)

| | Equilibram | Subida [s] mediana (mín–máx) | No topo [%] | RMS θ2 [°] | t̄c / mediana / p99 / máx [ms] | Iter. externas / internas |
|---|---|---|---|---|---|---|
| CHRONOS frozen | 1/16 | 1,50 | 7 | 0,16 | 1,28 / 1,48 / 1,94 / 2,86 | 1 / 83,8 |
| CHRONOS warm-start | 16/16 | 0,70 (0,66–1,22) | 100 | 0,16 | 0,22 / 0,17 / 1,67 / 2,23 | 1 / 14,9 |
| CHRONOS Taylor | 16/16 | 2,50 (0,96–6,68) | 100 | 0,18 | 0,38 / 0,17 / 1,65 / 3,33 | 1 / 26,5 |
| CHRONOS iterativo | 16/16 | 0,62 (0,62–0,64) | 100 | 0,16 | 0,34 / 0,18 / 6,28 / 8,24 | 1,18 / 22,2 |
| acados RTI | 16/16 | 0,90 (0,90–0,90) | 100 | 0,16 | 0,55 / 0,53 / 0,93 / 2,28 | 1 / 10,3 |
| acados SQP5 | 16/16 | 0,76 (0,76–0,76) | 100 | 0,16 | 2,41 / 2,36 / 3,71 / 6,16 | 5 / 49,8 |

Nenhuma amostra passou de Ts. Rodada representativa das figuras: semente 3.

O que muda em relação ao artigo submetido:

- o frozen equilibra 1/16, não 5/16;
- o iterativo continua o mais rápido e repetível, mas sobe em 0,62 s, não 1,52 s;
- o acados RTI não passa mais do topo (sobe em 0,90 s em todas as sementes), então a frase sobre as voltas a mais
  tem de sair;
- o Taylor fica mais lento e espalhado que o warm-start;
- o RMS no topo é ~0,16° em todos, porque a planta é igual ao modelo e não tem ruído; ele não diferencia mais os
  métodos;
- o CHRONOS é ~2,5× (warm-start) e ~1,6× (iterativo) mais rápido que o RTI na média, e 7 a 11× mais rápido que o
  SQP. No p99, o iterativo (6,3 ms) fica acima do RTI (0,9 ms);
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
