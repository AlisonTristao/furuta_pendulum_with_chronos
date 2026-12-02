# CHRONOS x acados em simulação

32 sementes, 15 s. Problema comum: `mpc.Np=40`, `mpc.horizonte=0.8`, `mpc.Q=10,100,10,1`, `mpc.Rdu=750`, `mpc.peso_exp=0`, `mpc.a_max=300`, `mpc.tau_max=0.41`. Mediana (mín–máx).

| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |
|---|---|---|---|---|---|---|---|
| CHRONOS (C) | 32/32 | 1.47 (0.56–4.28) | 95 (88–100) | 1.26 (0.15–2.21) | 0.009 (0.003–0.092) | 0.54 | 16.92 |
| acados | 32/32 | 1.78 (1.74–2.98) | 94 (88–95) | 1.90 (1.80–2.77) | 0.025 (0.014–0.228) | 16.17 | 188.68 |
