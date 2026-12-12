# Refazer a simulação do artigo (Seç. 4, figs. 5 a 8) num PC com MATLAB

Roteiro para um PC com MATLAB e Claude Code. Escrito em 12/12/2026.
Responda em português do Brasil. Antes de mudar código ou o artigo, explique o que vai fazer e espere o "sim".

## Por que refazer

- Os dados brutos da simulação do artigo (`results/comparison.mat` e `results/paper_figures_data.mat` do
  repositório do Vinícius) se perderam: estão no `.gitignore` e nunca foram versionados. As figs. 5 a 8 atuais
  foram extraídas dos PDFs vetoriais antigos (ver `LEIAME.md`).
- Os tempos de cálculo (fig. 8, Tabelas 2 e 3) precisam ser medidos de novo num PC com MATLAB, no mesmo setup
  do artigo. O simulador em C deste repositório (`simulacao_c/`) reproduz os estados, mas não os tempos
  (outro código do CHRONOS, outro PC, acados sem AVX2): os tempos dele saem de 2 a 4 vezes maiores.
- Ponto em aberto, a decidir com a usuária antes de rodar: o atrito viscoso do pêndulo da planta simulada.
  - `plant.mu2 = 1.2e-4` em `config/furuta_config.m` (o do artigo), enquanto o modelo do NMPC usa `phys.mu2 = 3e-4`.
  - Com essa diferença, o pêndulo chega ao topo com energia demais, passa e volta. Por isso, na simulação,
    nenhum solver sobe direto (swing-up ~1,5 s), pior que no pêndulo real.
  - Com a planta em 3e-4, todos sobem direto (0,7 a 1,5 s). Ver `simulacao_c/comparacao_*.png` e
    `simulacao_c/resumo.json`.
  - O artigo diz que 1,2e-4 "is that of the real pendulum"; essa frase também precisa ser revista.

## Passo a passo

1. Clonar os dois repositórios:
   - `git clone https://github.com/AlisonTristao/furuta_pendulum_with_chronos` (este; só para as figuras);
   - `git clone https://github.com/viniciusmorenosanches/furuta-chronos-acados` (a simulação MATLAB).
2. No repositório do Vinícius: instalar o acados (`acados/install_acados.m`) e rodar `setup_furuta`.
   Precisa de compilador C para MEX (`mex -setup C`).
3. Conferir com a usuária o valor de `plant.mu2` em `config/furuta_config.m` (ver acima).
4. Com o PC parado (sem outros programas pesados, na tomada, plano de energia de alto desempenho), rodar
   no MATLAB, nesta ordem:

       compare_chronos_acados    % 16 sementes x todos os solvers -> results/comparison.mat, comparison.md/.tex
       make_paper_figures        % corrida representativa e normas de P_k -> results/paper_figures_data.mat

   Para rodar com outro atrito da planta, mudar `plant.mu2`, rodar de novo e guardar os `results/*.mat` de cada
   valor numa pasta própria (o segundo sobrescreve o primeiro).
5. Exportar para o formato das figuras do artigo (no MATLAB, com `artigo_figuras/matlab` no path):

       exporta_dados_artigo('<clone do Vinícius>', '<este repo>/artigo_figuras/dados_matlab_mu2_1.2e-4')

   Na primeira vez, conferir as figuras geradas contra `results/*.png` do `make_paper_figures`
   (o `exporta_dados_artigo.m` foi escrito sem MATLAB à mão).
6. Fazer as figuras com o mesmo script do artigo (Python com matplotlib e LaTeX no PATH):

       cd artigo_figuras
       set FIG_DADOS=dados_matlab_mu2_1.2e-4
       set FIG_OUT=out_matlab_mu2_1.2e-4
       python figuras_artigo.py sim

   Na fig. 6(b), os limites do eixo das normas são fixos (1300 a 1600); ajustar em `f_sim_metodos_tempo` se os
   dados novos saírem disso.
7. Comparar com as figuras atuais (`out/`) e com as do simulador em C (`simulacao_c/`). Mostrar à usuária.
8. Guardar os dados para não perder de novo: o `exporta_dados_artigo` já copia `comparison.mat`,
   `paper_figures_data.mat`, `comparison.md` e `comparison.tex` para `dados_matlab_<...>/brutos/`. Fazer commit da
   pasta `dados_matlab_<...>/` inteira, com os brutos, na branch `main` deste repositório (pedir antes). No
   repositório do Vinícius, não fazer push sem a usuária pedir.

## O que muda no artigo depois (só com o OK da usuária)

- Figs. 5 a 8 (trocar os PDFs em `img/` no Overleaf).
- Tabelas 2 e 3 (números do `comparison.md`).
- O texto que cita os tempos e os swing-ups da Seç. 4, inclusive a frase de que o acados RTI dá voltas a mais
  e a frase sobre o atrito da planta.
- Regras do .tex: texto novo em `\REV{}`, texto preto removido em `\RMV{}`; texto vermelho removido é apagado.

## Arquivos

| Arquivo | O que é |
|---|---|
| `matlab/exporta_dados_artigo.m` | `comparison.mat` + `paper_figures_data.mat` -> .mat das figs. 5 a 8 |
| `figuras_artigo.py` | figuras do artigo; `FIG_DADOS`/`FIG_OUT` trocam as pastas; `sim` faz só as de simulação |
| `simulacao_c/rodar.py` | mesma simulação no simulador em C (prévia; não tem frozen nem Taylor) |
| `simulacao_c/exporta_plota.py` | CSVs do C -> .mat -> figuras e comparações lado a lado |
