# CHRONOS x acados em simulação

32 sementes, 15 s. Problema comum: `mpc.Np=40`, `mpc.horizonte=0.8`, `mpc.Q=10,100,10,1`, `mpc.Rdu=750`, `mpc.peso_exp=0`, `mpc.a_max=300`, `mpc.tau_max=0.41`. Mediana (mín–máx).

| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |
|---|---|---|---|---|---|---|---|
| CHRONOS (C) | 32/32 | 1.58 (1.22–1.76) | 94 (93–96) | 1.56 (0.33–1.97) | 0.009 (0.003–0.027) | 1.06 | 18.51 |
| acados | 32/32 | 1.78 (1.74–2.96) | 94 (87–94) | 1.95 (1.85–2.29) | 0.033 (0.028–0.188) | 16.69 | 236.11 |
