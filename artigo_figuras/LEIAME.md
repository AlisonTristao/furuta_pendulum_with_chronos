# Figuras do artigo CHRONOS (LPVS27) — figs. 4 a 10

Todas num padrão único (largura 3,4 in, fonte LaTeX, legenda acima dos painéis), feitas pelo `figuras_artigo.py`.
Os PDFs de `out/` são os que vão para o Overleaf (pasta `img/`, mesmos nomes).

## De onde vêm os dados

| Figura | Arquivo | Origem dos dados |
|---|---|---|
| 4 | `model_validation` | extraídos do PDF vetorial antigo (ajuste com o β antigo; refazer, ver o checklist) |
| 5 | `sim_methods_states` | simulação MATLAB de 14/12/2026 (`SIMULACAO_MATLAB.md`) |
| 6 | `sim_methods_timing` | idem |
| 7 | `sim_chronos_acados_states` | idem |
| 8 | `sim_chronos_acados_timing` | idem |
| 9 | `exp_states` | .mat brutos de 04/12 (β antigo), repositório furuta-chronos-acados |
| 10 | `exp_timing` | .mat brutos de 04/12 (β antigo), repositório furuta-chronos-acados |

- Figs. 5 a 8: rodada representativa = semente 3. Os dados completos (16 sementes × 6 controladores) estão em
  `dados/brutos_simulacao/` (`comparison.mat`, `paper_figures_data.mat`, `comparison.md`, `table.tex`).
- Fig. 4: curvas extraídas com quase a resolução original; erro de calibração dos eixos < 0,01 % (`calib_err_rel`
  no .json).
- Figs. 9 e 10: rodadas fixas, as mesmas da figura antiga (ESP32 r01, CHRONOS PC N6 r01, CHRONOS PC N40 r01,
  acados r02). Cópia dos dados usados em `dados/exp_dados_usados.mat`.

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
