# qLPV-MPC (CHRONOS) x NMPC (acados) in simulation (MATLAB)

16 seeds, 15 s, N = 40, Ts = 0.02 s, Q = [10  100   10    1], Rdu = 750. Balanced: an interval of >= 1 s with |θ2| < 0.35 rad. Capture: median (min–max) over the runs that balanced; upright and falls: median over all runs.
Computation time: wall clock of the MEX call (CHRONOS: rho + ZOH + all QPs; acados: solve()), all samples of all runs. 26.2.0.3476561 (R2026b) Update 3, PCWIN64.

CHRONOS: l_max = 5, eps_rho = 0.001 (iterative), Newton <= 100 per QP (stops at decrement < 1e-4). acados: Gauss-Newton, LM = 1, PARTIAL_CONDENSING_HPIPM (cond_N 20, BALANCE), BLASFEO X64_INTEL_HASWELL; SQP: <= 5 iterations, tol 1e-06. Generated C code compiled with -O3 -march=native -Wa,-muse-unaligned-vector-move (MinGW-w64 GCC).

| solver | balanced | capture [s] | upright [%] | falls | RMS θ2 [°] | t_c mean / median / p99 / max [ms] | t_c > Ts [%] | outer it. | inner it. |
|---|---|---|---|---|---|---|---|---|---|
| CHRONOS frozen | 5/16 | 6.12 (2.90–9.00) | 9 | 18 | 3.08 | 1.159 / 1.453 / 1.93 / 5.95 | 0.00 | 1.00 | 76.9 |
| CHRONOS warm-start | 16/16 | 0.66 (0.64–0.68) | 100 | 0 | 0.15 | 0.200 / 0.161 / 1.56 / 1.99 | 0.00 | 1.00 | 14.4 |
| CHRONOS Taylor | 16/16 | 2.06 (0.68–7.20) | 100 | 0 | 0.18 | 0.348 / 0.163 / 1.58 / 5.38 | 0.00 | 1.00 | 24.8 |
| CHRONOS iterative | 16/16 | 0.64 (0.64–0.64) | 100 | 0 | 0.15 | 0.287 / 0.163 / 5.42 / 7.08 | 0.00 | 1.16 | 21.0 |
| acados RTI | 16/16 | 0.92 (0.92–0.92) | 100 | 0 | 0.15 | 0.517 / 0.479 / 1.15 / 2.99 | 0.00 | 1.00 | 10.6 |
| acados SQP5 | 16/16 | 0.74 (0.74–0.74) | 100 | 0 | 0.15 | 2.452 / 2.366 / 5.11 / 6.86 | 0.00 | 4.98 | 50.9 |
