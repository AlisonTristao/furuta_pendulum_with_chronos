# Contexto do trabalho (passagem de bastão)

Atualizado em 02/12/2026. Leia primeiro este arquivo, depois `PLANO.md`, `README.md` e `simulacao/PROBLEMA.md`.

## O que é o projeto
Pêndulo de Furuta real com NMPC qLPV resolvido pelo CHRONOS (ponto interior), reescrito em C e rodando num
ESP32-S3. O mesmo código do controlador (`comum/`) roda no simulador do PC e no firmware. Operação pelo TraceView
(protocolo BTP numa USB). Detalhes do modelo e do hardware: `README.md`.

## Branches
- `main`: estado estável do projeto.
- `chronos`: trabalho do CHRONOS embarcado.
- `acados` (**atual**, a mais à frente): comparação CHRONOS x acados. Tudo está commitado e enviado a esta branch.

## Onde estamos: comparação CHRONOS x acados (artigo)
Objetivo: mesmo modelo, mesmo custo, mesmo N, mesma planta (RK4), mesmas sementes de condição inicial; comparar
sucesso do swing-up, tempo de subida, rms, tempo de cálculo e memória.

- Driver: `simulacao/compara.py` (custo comum no dicionário `CUSTO`) → `simulacao/resultados/comparacao.md`.
- Figuras: `simulacao/fig_compara.py` → `simulacao/resultados/compara_*.{png,pdf}` (tamanho de coluna do ICIT).
- Definição do problema nos dois solvers (o que é igual e o que difere): `simulacao/PROBLEMA.md`.
- Resultado atual (32 sementes, N40 uniforme, planta simples sem atrito/atraso/ruído): os dois sobem 32/32;
  CHRONOS captura em ~1,5 s, rms θ2 ~1,3°, t_calc médio ~0,5 ms; acados ~1,8 s, rms ~1,9°, t_calc médio ~16 ms
  (máx 189 ms). Restrições |θ̈1| ≤ a_max e |τ| ≤ tau_max entram nos dois (duras no CHRONOS, suaves no acados).
- acados usa Levenberg-Marquardt 10 (com 1 o QP falha) e HPIPM com 200 iterações; recomeço a frio se o QP falha.
- O texto do artigo foi tirado do repositório (fica fora daqui); os commits recentes só mexiam em figuras/tabelas.

## Correção do modelo: β = I2 + m2 l2² (11/12/2026)
- Antes β = m2 l2² (35 % menor): faltava o I2 da haste no sin²θ2 da inércia do braço. Agora β = δ (`comum/modelo.c`).
  Vale para o CHRONOS, o acados (β é parâmetro em tempo de execução: não precisa regerar), a planta simulada, o
  estimador e a identificação (`excita`: c_c = 1/2 não dá mais o l2; fica o l2 em uso).
- Validação nos ensaios reais de 01/12 (`ensaio_real/valida_beta.py`): previsão de θ2 a 0,2 s na subida erra 22,5° →
  18,6°; c_c medido 0,53 e 0,57 (antigo 0,37, novo 0,50).
- Sim (32 sementes): compara.py refeito, os dois sobem 32/32 (CHRONOS captura 1,58 s, rms 1,56°; acados 1,78 s,
  1,95°). Planta realista com β certo (furuta.ini como está, N6): controlador com β novo captura em 1,67 s, 94 % no
  topo, 1 queda; com β antigo 2,32 s, 89 %, 3 quedas. Na planta simples o rms de equilíbrio piorou (0,46° → 1,56°,
  sim biestável).
- Real (11/12): com a_max 300/tau_max 0,41 no QP caiu muito (69% e 5% no topo); o 98% de 01/12 foi antes dessas
  restrições, que agora ficam 0 no furuta.ini. `furuta -excita 5` com o β novo: L1 71,5 mm, I2 2,49e-5, μ2 9,1e-5
  (c_c 0,54); com eles, 95% e 97% no topo, 0 quedas (antes, 5-97% e quedas). Já no furuta.ini e gravado na placa.
- Falta: mais rodadas no real, baixar os .mat, refazer compara.py/figuras (o [fisico] mudou) e a robustez com o μ2 novo.

## Pendências (ver `PLANO.md`)
1. `simulacao/comparacao.ini` único fixando N, pesos, Ts e limites para os dois solvers (hoje espalhado entre
   `comum/acados/gera.py` e `comum/furuta.ini`).
2. **CHRONOS canônico por codegen (exigência)**: só via MATLAB Coder, **adiado até um PC com MATLAB**. O C gerado
   vai para `simulacao/chronos_canonico/gerado/` e entra no `sim` como mais um solver. Nada de MATLAB neste PC.
3. Deixar `a_max`/`tau_max` com o mesmo tratamento (duro ou suave) nos dois solvers, se possível (o acados fica
   infactível com `a_max` duro).
4. Custo em malha fechada e figuras de tempo de cálculo por passo.
5. Seção do artigo: blocagem (N6 de passo variável ≈ N40 uniforme), tempo por passo e heap no ESP32, ensaios reais.

## Como rodar
- Simulação: `cd simulacao && make` (gera `sim.exe`, `sim_acados_N40.exe`), depois `python compara.py` e
  `python fig_compara.py`.
- Ensaio real com controle pelo PC: `ensaio_real/` (`ext_ctl`, `ensaio_ext.py`, séries com temperatura do driver);
  precisa do TraceView e da placa.

## Armadilhas já conhecidas
- A sintonia só em simulação falhou 3x no pêndulo real (o motor de passo perde passos); validar sempre no real.
- Gravar o ESP32-S3 sem botões: ver instruções do TraceView (`btp -bootloader`); a placa só fala com o TraceView
  pelo submódulo TraceKit (Serial ou TCP criptografado).
- Executáveis `.exe` são gerados pelo `make`; não são fonte.
