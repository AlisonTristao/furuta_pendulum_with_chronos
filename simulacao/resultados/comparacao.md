# CHRONOS x acados em simulação

16 sementes, 15 s. Problema comum: `mpc.Np=40`, `mpc.horizonte=0.8`, `mpc.Q=10,100,10,1`, `mpc.Rdu=750`, `mpc.peso_exp=0`, `mpc.a_max=300`, `mpc.tau_max=0`. Mediana (mín–máx).

| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |
|---|---|---|---|---|---|---|---|
| CHRONOS (C) | 16/16 | 1.12 (0.60–3.50) | 100 (89–100) | 0.17 (0.15–2.17) | 0.003 (0.003–0.036) | 0.48 | 4.24 |
| acados | 13/16 | 1.52 (1.50–1.52) | 95 (75–100) | 1.27 (1.12–1.30) | 0.010 (0.009–0.011) | 7.25 | 46.32 |
