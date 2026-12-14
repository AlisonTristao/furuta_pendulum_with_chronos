# qLPV-MPC (CHRONOS) x NMPC (acados) in simulation (MATLAB)

16 seeds, 15 s, N = 40, Ts = 0.02 s, Q = [10  100   10    1], Rdu = 750. Balanced: an interval of >= 1 s with |θ2| < 0.35 rad. Capture: median (min–max) over the runs that balanced; upright and falls: median over all runs.
Computation time: wall clock of the MEX call (CHRONOS: rho + ZOH + all QPs; acados: solve()), all samples of all runs. 26.2.0.3476561 (R2026b) Update 3, PCWIN64.

CHRONOS: l_max = 5, eps_rho = 0.001 (iterative), Newton <= 100 per QP (stops at decrement < 1e-4). acados: Gauss-Newton, LM = 1, PARTIAL_CONDENSING_HPIPM (cond_N 20, BALANCE), BLASFEO X64_INTEL_HASWELL; SQP: <= 5 iterations, tol 1e-06. Generated C code compiled with -O3 -march=native -Wa,-muse-unaligned-vector-move (MinGW-w64 GCC).

| solver | balanced | capture [s] | upright [%] | falls | RMS θ2 [°] | t_c mean / median / p99 / max [ms] | t_c > Ts [%] | outer it. | inner it. |
|---|---|---|---|---|---|---|---|---|---|
| CHRONOS frozen | 1/16 | 1.50 (1.50–1.50) | 7 | 20 | 0.16 | 1.281 / 1.481 / 1.94 / 2.86 | 0.00 | 1.00 | 83.8 |
| CHRONOS warm-start | 16/16 | 0.70 (0.66–1.22) | 100 | 0 | 0.16 | 0.223 / 0.172 / 1.67 / 2.23 | 0.00 | 1.00 | 14.9 |
| CHRONOS Taylor | 16/16 | 2.50 (0.96–6.68) | 100 | 0 | 0.18 | 0.381 / 0.165 / 1.65 / 3.33 | 0.00 | 1.00 | 26.5 |
| CHRONOS iterative | 16/16 | 0.62 (0.62–0.64) | 100 | 0 | 0.16 | 0.338 / 0.179 / 6.28 / 8.24 | 0.00 | 1.18 | 22.2 |
| acados RTI | 16/16 | 0.90 (0.90–0.90) | 100 | 0 | 0.16 | 0.552 / 0.526 / 0.93 / 2.28 | 0.00 | 1.00 | 10.3 |
| acados SQP5 | 16/16 | 0.76 (0.76–0.76) | 100 | 0 | 0.16 | 2.405 / 2.358 / 3.71 / 6.16 | 0.00 | 5.00 | 49.8 |
