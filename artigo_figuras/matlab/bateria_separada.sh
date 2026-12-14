#!/usr/bin/env bash
# Bateria da Seç. 4 do artigo, um processo do MATLAB por controlador (run_separately.m, do patch
# furuta-chronos-acados_b377183.patch). Rodar no Git Bash:
#
#   VINI=/c/Users/PC/git/furuta-chronos-acados bash artigo_figuras/matlab/bateria_separada.sh
#
# Variáveis (com os valores do PC de 14/12/2026):
#   VINI            clone do furuta-chronos-acados no b377183 com o patch aplicado e o acados instalado
#   MATLAB          matlab.exe do R2026b
#   MW_MINGW64_LOC  pasta mingw64 do compilador do mex (WinLibs GCC)
# Logs de cada etapa em $VINI/results/sep/logs/.
set -e
VINI=${VINI:-/c/Users/PC/git/furuta-chronos-acados}
MATLAB=${MATLAB:-"/c/Program Files/MATLAB/R2026b/bin/matlab.exe"}
export MW_MINGW64_LOC=${MW_MINGW64_LOC:-'C:\Users\PC\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64'}
export PATH="$(cygpath -u "$MW_MINGW64_LOC")/bin:$PATH"

cd "$VINI"
rm -rf results/sep results/comparison.mat results/paper_figures_data.mat
mkdir -p results/sep/logs

etapa() { echo "[$(date +%T)] $1"; "$MATLAB" -batch "$3" > "results/sep/logs/$2.log" 2>&1; }

etapa "codegen (CHRONOS MEX + acados RTI e SQP)" gen "run_separately('gen')"
for k in 1 2 3 4 5 6; do
  etapa "controlador $k sozinho" run$k "run_separately('run', $k)"
  grep -E '\(alone' "results/sep/logs/run$k.log"
done
etapa "junção" merge "run_separately('merge')"
FURUTA_LOAD_RUNS=1 etapa "tabelas (comparison.md, table.tex)" tabelas "compare_chronos_acados"
etapa "figuras e normas de P_k" figuras "make_paper_figures"
echo "[$(date +%T)] fim: $VINI/results/comparison.md"
