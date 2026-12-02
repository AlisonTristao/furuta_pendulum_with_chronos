# CHRONOS x acados em simulação

16 sementes, 15 s. Problema comum: `mpc.Np=40`, `mpc.horizonte=0.8`, `mpc.Q=10,100,10,1`, `mpc.Rdu=750`, `mpc.peso_exp=0`, `mpc.a_max=300`, `mpc.tau_max=0`. Mediana (mín–máx).

| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |
|---|---|---|---|---|---|---|---|
| CHRONOS (C) | 16/16 | 1.49 (0.56–2.54) | 94 (88–100) | 1.77 (0.90–2.45) | 0.040 (0.035–0.112) | 0.72 | 4.13 |
| acados | 13/16 | 1.52 (1.50–1.56) | 94 (60–100) | 1.54 (1.28–1.67) | 0.039 (0.037–0.040) | 17.81 | 49.70 |
