# CHRONOS x acados em simulação

16 sementes, 15 s. Problema comum: `mpc.Np=40`, `mpc.horizonte=0.8`, `mpc.Q=10,100,10,1`, `mpc.Rdu=750`, `mpc.peso_exp=0`, `mpc.a_max=300`, `mpc.tau_max=0`. Mediana (mín–máx).

| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |
|---|---|---|---|---|---|---|---|
| CHRONOS (C) | 16/16 | 1.60 (0.58–3.88) | 94 (87–100) | 2.07 (1.07–2.88) | 0.030 (0.025–0.176) | 0.58 | 3.95 |
| acados | 13/16 | 1.56 (1.50–2.86) | 95 (86–95) | 1.81 (1.52–2.60) | 0.028 (0.026–0.194) | 8.91 | 54.00 |
