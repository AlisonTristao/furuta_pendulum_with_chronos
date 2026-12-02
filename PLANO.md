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
- [ ] **CHRONOS canônico por codegen (exigência)** — **adiado** até uma sessão num PC com MATLAB. Lá: MATLAB Coder
      no toolbox do CHRONOS, o C gerado vai para `simulacao/chronos_canonico/gerado/` e entra no `sim` como mais um
      solver. Até lá, nada de MATLAB neste PC.
- [x] Driver de comparação: `simulacao/compara.py` (custo comum no dicionário `CUSTO`, mesmas sementes) →
      `simulacao/resultados/comparacao.md`. Por enquanto com a nossa versão do CHRONOS em C.
- [ ] Figuras da comparação (trajetórias sobrepostas, tempo de cálculo por passo) e custo em malha fechada.

## 2. CHRONOS embarcado (`firmware/`, `ensaio_real/`)

- Firmware ESP32-S3 com o controlador em float, horizonte com passo variável (blocagem), bench de tempo por etapa.
- `ensaio_real/`: controle pelo PC (`ext_ctl`), séries de ensaios com temperatura do driver, download dos `.mat`,
  figuras no padrão do artigo.
- [ ] Seção do artigo: blocagem (N6 de passo variável ≈ N40 uniforme), tempo por passo e heap no ESP32, ensaios reais.

## Organização feita

- `pc/` dividido em `simulacao/` e `ensaio_real/`; `furuta.ini` e `periodo.c` foram para `comum/`.
- `lixeira/`: `TESTE_PSRAM_LAG.txt`, `validacao/compara_python.py`, CSVs soltos do antigo `pc/`.
- Executáveis antigos do `pc/` apagados (são gerados pelo `make`).
