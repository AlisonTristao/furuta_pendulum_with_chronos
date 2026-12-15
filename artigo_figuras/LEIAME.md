# Figuras do artigo CHRONOS (LPVS27) — figs. 4 a 10

Todas num padrão único (largura 3,4 in, fonte LaTeX, legenda acima dos painéis), feitas pelo `figuras_artigo.py`.
Os PDFs de `out/` são os que vão para o Overleaf (pasta `img/`, mesmos nomes).

## De onde vêm os dados

| Figura | Arquivo | Origem dos dados |
|---|---|---|
| 4 | `model_validation` | multisseno de 14/12/2026 (`ensaios/campanha/validation_2026-12-14`), `matlab/mv_dados.m` |
| 5 | `sim_methods_states` | simulação MATLAB de 14/12/2026 (`SIMULACAO_MATLAB.md`) |
| 6 | `sim_methods_timing` | idem |
| 7 | `sim_chronos_acados_states` | idem |
| 8 | `sim_chronos_acados_timing` | idem |
| 9 | `exp_states` | campanha de 14/12/2026 (`ensaios/campanha/2026-12-14`, 10 rodadas × 4 braços) |
| 10 | `exp_timing` | campanha de 14/12/2026 (`ensaios/campanha/2026-12-14`) |

- Figs. 5 a 8: rodada representativa = semente 3. Os dados completos (16 sementes × 6 controladores) estão em
  `dados/brutos_simulacao/` (`comparison.mat`, `paper_figures_data.mat`, `comparison.md`, `table.tex`).
- Fig. 4: `furuta -excita 3` (`ensaio_real/campanha/run_validation.py`); `matlab/mv_dados.m` (cópia do
  make_validation_figure.m do furuta-chronos-acados, com o θ2 do firmware atual) ajusta J2/μ2 nos trechos 1–2 e valida
  no 3: J2 2,689e-5, μ2 8,21e-5, fit 94,5 %. O modelo do NMPC (`furuta -ident`: 2,750e-5 / 1,113e-4) dá 82,6 %
  nesse trecho (`fit_modelo_nmpc` no .mat).
- Figs. 9 e 10: campanha de 14/12/2026 (J2 2,750e-5, μ2 1,113e-4 do `furuta -ident`; Q 10,100,10,1, RΔ 750,
  impulso 50/300; CHRONOS N40 com max_iter 100 como na simulação). Rodada representativa = subida mais perto da
  mediana do braço (ESP32 r02, CHRONOS PC N6 r09, CHRONOS PC N40 r02, acados r01). Cópia dos dados usados em
  `dados/exp_dados_usados.mat`. `dados/exp_states.mat` e `exp_timing.mat` são as curvas extraídas do PDF antigo
  (04/12, β antigo), só como referência.

## Pastas

- `dados/` — um .mat por figura (curvas `cNN` com x, y, eixo, rótulo, cor, espessura, tracejado); figs. 4, 9 e 10
  também têm um .json (eixos, ticks, textos, erro de calibração). `brutos_simulacao/`: saída do MATLAB.
- `originais/` — figuras antigas das figs. 4, 9 e 10 (EPS convertidos para PDF), fonte da extração.
- `out/` — figuras do artigo (PDF vetorial + PNG de prévia).
- `matlab/exporta_dados_artigo.m` — `comparison.mat` + `paper_figures_data.mat` do MATLAB -> .mat das figs. 5 a 8.

## Como refazer

Figuras (matplotlib e LaTeX no PATH; use o `.venv` do repositório):

    .venv\Scripts\python.exe artigo_figuras\figuras_artigo.py        # todas
    .venv\Scripts\python.exe artigo_figuras\figuras_artigo.py sim    # só as de simulação (figs. 5 a 8)

`FIG_DADOS` e `FIG_OUT` trocam as pastas de dados e de saída. O caminho dos ensaios reais pode ser trocado pela
variável `FURUTA_EXP`.

Extração de um PDF vetorial (precisa de PyMuPDF):

    python -I extrair.py originais/model_validation.pdf dados/model_validation

Simulação (figs. 5 a 8): ver `SIMULACAO_MATLAB.md`.
