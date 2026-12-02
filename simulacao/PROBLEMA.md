# O problema de otimização nos dois solvers

Configuração: `compara.py` (`CUSTO`) sobre o `comum/furuta.ini`. Os dois montam o problema a partir do mesmo
`mpc_config` (`comum/qlpv_mpc.c` → `chronos_cria` ou `mpc_acados_cria`).

| item | CHRONOS | acados | igual? |
|---|---|---|---|
| horizonte | N40, passo uniforme de 20 ms (0,8 s) | idem | sim |
| custo de estado | ½‖x_k − ref‖²_Q, k = 1..N, Q = 10,100,10,1 | idem | sim |
| custo de entrada | ½·Rdu·Δu², Rdu = 750 | idem | sim |
| terminal | 2P do DLQR no topo | idem (mesma matriz P) | sim |
| u e Δu | duros | duros | sim |
| θ1, dθ1, dθ2 | suaves, folga L1 com peso qv | suaves, folga L1 com o mesmo qv | sim |
| \|θ̈1\| ≤ a_max | **duro** | **suave** (folga L1, peso 1e3) | não |
| \|τ\| ≤ tau_max (torque do motor, não linear) | **duro**, τ = C(ρ)x + D(ρ)u refeito a cada iteração dos ρ | **suave** (folga L1, peso 1e5), τ(x, u) exato linearizado a cada iteração do SQP | não (duro × suave) |
| modelo de predição | qLPV: modelo congelado em ρ, ZOH exato, laço dos ρ | não linear exato, RK4 (1 subpasso) | não (é o que se compara) |
| iterações | 5 do laço dos ρ, cada uma um QP por ponto interior | 5 do SQP, cada uma um QP no HPIPM | mesmo número |
| regularização | nenhuma | Levenberg-Marquardt 10 (com 1 o QP falha) | não muda o ótimo, só os iterados |

Diferenças que dá para eliminar:
- **a_max**: deixar suave nos dois (ou duro nos dois). Ficou suave no acados porque, duro, o QP ficava infactível.
- **LM**: é do método, não do problema, mas com só 5 iterações muda a solução que chega na planta.

A diferença do modelo (qLPV × não linear exato) é a própria comparação.
