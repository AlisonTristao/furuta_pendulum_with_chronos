# Plano

Duas frentes, cada uma com a sua pasta:

1. **Comparação em simulação: CHRONOS x acados com a mesma função custo** → `simulacao/`
2. **CHRONOS embarcado** (blocagem/horizonte variável, float, ESP32-S3, ensaios reais) → `firmware/` + `ensaio_real/`

O controlador em C (`comum/`) é um só e serve às duas.

## 1. Comparação em simulação (`simulacao/`)

Objetivo: mesmo modelo, mesmo custo, mesmo N, mesma planta (RK4), mesmas condições iniciais. Comparar sucesso do
swing-up, tempo de subida, custo atingido em malha fechada, tempo de cálculo e memória.

- [ ] **acados em C** — já existe: `comum/acados/gera.py` → código C gerado (`simulacao/acados_N40/` para N40
      uniforme). Falta: um `simulacao/comparacao.ini` único que fixe N, pesos, Ts e limites para os dois, e gerar o
      acados a partir dele (hoje o N/pesos estão espalhados entre `gera.py` e `furuta.ini`).
- [ ] **CHRONOS canônico** — o CHRONOS original é toolbox MATLAB. Sem MATLAB neste PC, as opções:
  - **A. (recomendada)** Tomar o nosso `comum/chronos.c` como o canônico em C e **validar** contra o MATLAB uma vez,
    noutro PC com MATLAB: um script `chronos_canonico/valida.m` roda o toolbox em K estados salvos (CSV gerado aqui)
    e grava as soluções; aqui um teste compara. Sem codegen, sem MATLAB no dia a dia.
  - B. MATLAB Coder noutro PC (licença do Coder), traz o C gerado para `chronos_canonico/gerado/` e compila no sim.
    Mais fiel, mas depende de licença e o C do Coder é pesado.
  - C. Octave: roda o .m do CHRONOS (se não usar nada exclusivo do MATLAB), mas **não faz codegen**; serve só para
    a validação da opção A sem precisar de MATLAB.
- [ ] Driver de comparação: `sim_estat.py` rodando os dois executáveis com as mesmas sementes → tabela + figuras
      em `simulacao/resultados/`.

## 2. CHRONOS embarcado (`firmware/`, `ensaio_real/`)

- Firmware ESP32-S3 com o controlador em float, horizonte com passo variável (blocagem), bench de tempo por etapa.
- `ensaio_real/`: controle pelo PC (`ext_ctl`), séries de ensaios com temperatura do driver, download dos `.mat`,
  figuras no padrão do artigo.
- [ ] Seção do artigo: blocagem (N6 de passo variável ≈ N40 uniforme), tempo por passo e heap no ESP32, ensaios reais.

## Organização feita

- `pc/` dividido em `simulacao/` e `ensaio_real/`; `furuta.ini` e `periodo.c` foram para `comum/`.
- `lixeira/`: `TESTE_PSRAM_LAG.txt`, `validacao/compara_python.py`, CSVs soltos do antigo `pc/`.
- Executáveis antigos do `pc/` apagados (são gerados pelo `make`).
