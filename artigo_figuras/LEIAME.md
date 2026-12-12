# Figuras do artigo CHRONOS (LPVS27) — figs. 4 a 10

Refeitas em 11/12/2026 num padrão único (largura 3,4 in, fonte LaTeX, legenda acima dos painéis),
com as correções do `CHECKLIST_ARTIGO.md` (seção "Figuras"). Os PDFs de `out/` são os que estão no Overleaf
(pasta `img/`, mesmos nomes; os .eps antigos foram apagados de lá).

## De onde vêm os dados

| Figura | Arquivo | Origem dos dados |
|---|---|---|
| 4 | `model_validation` | extraídos do PDF vetorial antigo |
| 5 | `sim_methods_states` | extraídos do PDF vetorial antigo |
| 6 | `sim_methods_timing` | extraídos do PDF vetorial antigo |
| 7 | `sim_chronos_acados_states` | extraídos do PDF vetorial antigo |
| 8 | `sim_chronos_acados_timing` | extraídos do PDF vetorial antigo |
| 9 | `exp_states` | .mat brutos de 04/12 (β antigo), repositório furuta-chronos-acados |
| 10 | `exp_timing` | .mat brutos de 04/12 (β antigo), repositório furuta-chronos-acados |

- Os .mat originais da simulação MATLAB (`comparison.mat`, `paper_figures_data.mat`) se perderam. Se aparecerem,
  eles têm prioridade sobre os dados extraídos.
- Extração: curvas com quase a resolução original (750 pontos em 15 s). Erro de calibração dos eixos < 0,01 %
  (ticks × rótulos; ver `calib_err_rel` em cada .json).
- Figs. 9 e 10: no PDF antigo as curvas abaixo de 0,1 ms estavam cortadas, por isso vieram dos .mat brutos.
  Rodadas fixas, as mesmas da figura antiga: ESP32 r01, CHRONOS PC N6 r01, CHRONOS PC N40 r01, acados r02
  (θ1 e u batem com o PDF antigo, erro ≤ 0,005). Cópia dos dados usados em `dados/exp_dados_usados.mat`.

## Pastas

- `dados/` — um .mat por figura (curvas `cNN` com x, y, eixo, rótulo, cor, espessura, tracejado) e um .json
  (eixos, limites, ticks, textos, legendas, erro de calibração).
- `originais/` — figuras antigas (EPS convertidos para PDF), fonte da extração.
- `out/` — figuras novas (PDF vetorial + PNG de prévia).
- `comparacao_original_x_novo.pdf` — uma figura por página, antiga × nova.

## Como refazer

Extração (precisa de PyMuPDF; o Python do PlatformIO tem):

    python -I extrair.py originais/sim_methods_states.pdf dados/sim_methods_states

Figuras (precisa de matplotlib e de LaTeX no PATH; use o `.venv` do repositório):

    .venv\Scripts\python.exe artigo_figuras\figuras_artigo.py

O caminho dos ensaios reais pode ser trocado pela variável `FURUTA_EXP`.

## Simulação refeita (figs. 5 a 8)

Roteiro para refazer a simulação em MATLAB e trocar as figs. 5 a 8: `SIMULACAO_MATLAB.md`.
Prévia no simulador em C deste repositório, com as duas plantas: `simulacao_c/` (`comparacao_*.png`).
