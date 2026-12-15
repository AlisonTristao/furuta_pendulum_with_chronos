# Checklist do artigo CHRONOS (LPVS27) — o que falta

> **15/12/2026: artigo fechado.** Simulação final (Seç. 4) e campanha real de 14/12 (Seç. 5) levadas ao Overleaf,
> com os parâmetros do `furuta -ident` de 14/12; resultados no README. Os itens abaixo ficam como histórico.

Estado em 14/12/2026 (simulações refeitas); revisão do texto no Overleaf em 11/12 (projeto `LPVS27_Furuta_CHRONOS`).
Origem: `Checklists - artigo CHRONOS.txt` (comentários do revisor). Mudanças no artigo ficam em vermelho:
`\REV{...}` para texto novo, `\RMV{...}` para texto removido.

O código das simulações e figuras do artigo (MATLAB: `make_validation_figure.m`, `compare_chronos_acados.m`,
`make_paper_figures.m`, `config/`) está no repositório do Vinícius:
https://github.com/viniciusmorenosanches/furuta-chronos-acados (ramos `main` e `experimentos-ufsc`, commit b377183).

## 1) Testes e coisas para refazer (por causa do β)

### Código
- [~] Aplicar o `beta_I2.patch` — o β novo (β = I2 + m2 l2²) entrou **fixo** no código (commit 916e9ba), sem a chave
      `fisico.beta_I2` 0/1. O patch não está neste PC.
- [x] Recompilar e gravar o firmware com o β novo (11/12; `furuta.ini` com o modelo do `-excita`).
- [ ] Recompilar o `ext_ctl` (CHRONOS e acados) com o β novo e conferir.
- [ ] Na placa, `ini -show` com `beta_I2 = 1` — só faz sentido se a chave 0/1 for criada.

### Validação do modelo
- [x] Rodar o `make_validation_figure` de novo com o β novo (14/12): J2 = 2,624e-5, μ2 = 1,162e-4, fit de 91,7 %
      na rodada de validação (antes: 2,91e-5, 1,17e-4, 92 %). Falta trocar no texto da Seç. 3.3.
- [x] μ2 de sintonia (3e-4): abandonado. O NMPC e a planta simulada usam o μ2 do multisseno (1,16e-4).
- [ ] Fig. 4: refazer com o ajuste novo (`results/model_validation.eps` do `make_validation_figure`; a de
      `artigo_figuras/dados` foi extraída do PDF antigo).
- [ ] (opcional) Figura do replay do swing-up (real × modelo antigo × modelo novo), painel (c) na validação.

### Ensaios na planta real (β novo × antigo, alternando no mesmo dia)
- [ ] Criar a chave `fisico.beta_I2` (0/1) para poder alternar; sem ela não dá para comparar no mesmo dia.
- [ ] ESP32, horizonte reduzido: 10 com β novo e 10 com β antigo.
- [ ] PC, horizonte cheio, CHRONOS: 10 com β novo e 10 com β antigo.
- [ ] PC, horizonte cheio, acados RTI: 10 com β novo.
- [ ] Decidir se a campanha nova substitui a de 04/12 ou se entram as duas.
- Feito em 11/12, só com o β novo: embarcado 95–100 % no topo; CHRONOS no PC 66–100 % (ver commits de 11/12).

### Simulações (MATLAB, seção 4)
- [x] Configuração como no texto do artigo (14/12), não como o item antigo daqui: curso de 1,46 rad, planta com os
      parâmetros do NMPC (μ2 = 1,16e-4) e sem atrito seco (tc2 = 0).
- [x] Rodar de novo `compare_chronos_acados` e `make_paper_figures` (14/12, i5-13400F, um processo do MATLAB por
      controlador): dados e figs. 5 a 8 em `artigo_figuras/`, resultados no README. Falta levar ao artigo:
      tabelas 2 e 3, figs. 5 a 8 no `img/`, texto da Seç. 4 (frozen 1/16, RTI sem overshoot, tempos) e a frase do
      hardware.
- [ ] Rodar também com o horizonte reduzido, para ver se bate com o real (~0,6 s).
- [ ] acados: mais passos de RK4 ou IRK, sem LM e com warm start; ver se o overshoot do RTI muda.
- [~] Conferir as contagens de linhas da tabela 4 — ver abaixo.

#### Tabela 4: contagem de linhas (11/12)
| Linha da tabela | No artigo | Recontado | Situação |
|---|---|---|---|
| CHRONOS, código do solver (`chronos.c` + `chronos.h`) | 1,2×10³ | 1.174 | ✔ bate |
| acados, código gerado para o problema (N6, `common/acados/generated`, .c + .h) | 9,2×10³ | 9.191 | ✔ bate |
| acados + HPIPM + BLASFEO (commit 5033648 do submódulo do firmware) | 4,4×10⁵ | ver abaixo | ✘ não reproduzi |

Contagem do acados (pasta `acados/` + `external/hpipm` + `external/blasfeo`; linhas físicas):

| Definição | Linhas |
|---|---|
| .c, .h e .S (assembly), kernels de todas as arquiteturas, com testes e exemplos | 1,12×10⁶ |
| Idem, sem testes, exemplos, benchmarks e experimental | 9,8×10⁵ |
| Só .c e .h (sem assembly), com testes e exemplos | 5,0×10⁵ |
| Só .c e .h, sem testes e exemplos | 4,0×10⁵ |
| Só o que o ESP32 compila (kernels GENERIC), sem testes e exemplos (aprox.) | 3,5×10⁵ |

- Nenhuma definição dá 4,4×10⁵. A nota (a) da tabela diz "including kernels for all target architectures", o que
  levaria a ~1×10⁶. **Decidir a definição** e ajustar o número e a nota (a).
- A conclusão não muda: o acados tem de ~300 a ~1000 vezes mais linhas que o CHRONOS.
- Script usado: `conta.py` (pasta temporária; refazer se preciso: percorre as pastas e conta linhas de .c/.h/.S).

## 2) Mudanças no texto do artigo

### Texto
- [x] Intro: o que há de novo no CHRONOS (eliminação das folgas + Riccati, custo linear no horizonte; diferença
      para o LPV-PILOT) e o quanto é mais rápido (nossos números contra o acados).
- [x] Intro: comparação com o acados, como Homburger et al. (2026) — que usaram acados num dSPACE e não compararam
      com outro solver.
- [x] Notas do N6 na pág. 12: a nota foi apagada (o conteúdo já estava no texto).
- [x] "capture": já estava trocado por "stabilise" no texto todo. Falta conferir se aparece dentro das figuras.
- [ ] Link do repositório dos componentes (nota na seção 3) — falta o link.
- [x] N6/N40 no texto da seção 5 → por extenso: "six-stage nonuniform problem" e "forty-stage uniform problem"
      (o "reduced/full horizon" da revisão anterior estava errado: os dois têm o mesmo horizonte de 0,8 s).
      As tabelas 4 e 5 seguem com $N_p=6$ / $N_p=40$.

### Notação
- [x] P_f → Q_f (peso terminal), para não confundir com P̂_k e 𝒫.
- [x] sat_𝒫 definido (caixa 𝒫, corte por componente); sat(θ̇ᵢ, θ̄̇) definido como corte em ±θ̄̇.

### Citações que não estavam no .bib
- [x] Alamir (2026), arXiv 2607.14600 — frase nova na intro.
- [x] "Hespe e Morato, Automatica 2024" não existe com os dois autores. Entraram Morato (2024), Automatica 167,
      111794 (Taylor), e Hespe & Werner (2021), CDC (iterativo) — frase nova na seção 4.

### Figuras (precisam refazer os gráficos)
- [ ] Foto da plataforma real, como no vídeo (pág. 7) — falta a imagem.
- [ ] Fig. 4: falta a referência, e a legenda está em cima das curvas.
- [~] Fig. 5(b): a legenda em LaTeX já diz qual é ‖P_k‖ e qual é ‖P̂_k‖; falta dentro do gráfico.
- [ ] Figs. 6(b) e 8(b): falta a referência do θ2.
- [ ] Fig. 9(b): ver a linha e o rótulo do Ts.
- [ ] Figs. 8 e 9: ainda está escrito N6 e N40 na legenda dos gráficos. Usar os mesmos nomes do texto
      ("six-stage nonuniform" / "forty-stage uniform") ou "$N_p=6$" / "$N_p=40$", como nas tabelas.

### Depois dos testes novos
- [ ] Atualizar os números das seções 3.4, 4 e 5, tabelas e figuras (inclui a frase nova da intro com
      1,25–2× / 5–8× / pior caso 3× menor).
- [ ] Rever a discussão simulação × real e as conclusões.
- [ ] Tirar a nota laranja do β quando tudo estiver refeito.

## Observações
- Com as mudanças de 11/12, o PDF passou de 16 para 17 páginas: conferir o limite do LPVS.
- Comentário do Ariel no .tex (linha ~991, comentado): sugere uma tabela com os métodos testados por plataforma.
  Não está no checklist; não foi feito.
- Não mexemos no "Related works" (que agora repete parte da intro) nem no `\RMV{-S3}` das contribuições.
