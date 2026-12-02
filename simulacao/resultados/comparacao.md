# CHRONOS x acados em simulação

16 sementes, 15 s. Problema comum: `mpc.Np=40`, `mpc.horizonte=0.8`, `mpc.Q=10,100,10,1`, `mpc.Rdu=750`, `mpc.peso_exp=0`, `mpc.a_max=300`, `mpc.tau_max=0.41`. Mediana (mín–máx).

| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |
|---|---|---|---|---|---|---|---|
| CHRONOS (C) | 16/16 | 1.08 (0.58–4.28) | 100 (88–100) | 0.17 (0.15–2.21) | 0.003 (0.003–0.092) | 0.52 | 3.63 |
| acados | 16/16 | 1.78 (1.74–2.98) | 94 (88–95) | 1.92 (1.80–2.77) | 0.026 (0.014–0.228) | 9.25 | 59.68 |
