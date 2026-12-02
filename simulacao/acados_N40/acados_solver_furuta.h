/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * The 2-Clause BSD License
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.;
 */

#ifndef ACADOS_SOLVER_furuta_H_
#define ACADOS_SOLVER_furuta_H_

#include "acados/utils/types.h"

#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"

#define FURUTA_NX     5
#define FURUTA_NZ     0
#define FURUTA_NU     1
#define FURUTA_NP     10
#define FURUTA_NP_GLOBAL     0
#define FURUTA_NBX    3
#define FURUTA_NBX0   5
#define FURUTA_NBU    1
#define FURUTA_NSBX   3
#define FURUTA_NSBU   0
#define FURUTA_NSH    2
#define FURUTA_NSH0   2
#define FURUTA_NSG    0
#define FURUTA_NSPHI  0
#define FURUTA_NSHN   0
#define FURUTA_NSGN   0
#define FURUTA_NSPHIN 0
#define FURUTA_NSPHI0 0
#define FURUTA_NSBXN  3
#define FURUTA_NS     5
#define FURUTA_NS0    2
#define FURUTA_NSN    3
#define FURUTA_NG     1
#define FURUTA_NBXN   3
#define FURUTA_NGN    0
#define FURUTA_NY0    5
#define FURUTA_NY     5
#define FURUTA_NYN    4
#define FURUTA_N      40
#define FURUTA_NH     2
#define FURUTA_NHN    0
#define FURUTA_NH0    2
#define FURUTA_NPHI0  0
#define FURUTA_NPHI   0
#define FURUTA_NPHIN  0
#define FURUTA_NR     0

#ifdef __cplusplus
extern "C" {
#endif


// ** capsule for solver data **
typedef struct furuta_solver_capsule
{
    // acados objects
    ocp_nlp_in *nlp_in;
    ocp_nlp_out *nlp_out;
    ocp_nlp_out *sens_out;
    ocp_nlp_solver *nlp_solver;
    void *nlp_opts;
    ocp_nlp_plan_t *nlp_solver_plan;
    ocp_nlp_config *nlp_config;
    ocp_nlp_dims *nlp_dims;

    // number of expected runtime parameters
    unsigned int nlp_np;

    /* external functions */

    // dynamics

    external_function_external_param_casadi *discr_dyn_phi_fun;
    external_function_external_param_casadi *discr_dyn_phi_fun_jac_ut_xt;





    // cost






    // constraints
    external_function_external_param_casadi *nl_constr_h_fun_jac;
    external_function_external_param_casadi *nl_constr_h_fun;






    external_function_external_param_casadi nl_constr_h_0_fun_jac;
    external_function_external_param_casadi nl_constr_h_0_fun;







} furuta_solver_capsule;

ACADOS_SYMBOL_EXPORT furuta_solver_capsule * furuta_acados_create_capsule(void);
ACADOS_SYMBOL_EXPORT int furuta_acados_free_capsule(furuta_solver_capsule *capsule);

ACADOS_SYMBOL_EXPORT int furuta_acados_create(furuta_solver_capsule * capsule);

ACADOS_SYMBOL_EXPORT int furuta_acados_reset(furuta_solver_capsule* capsule, int reset_qp_solver_mem, int reset_numerical_values, int reset_solver_options, int reset_x_to_x0_bar);

/**
 * Generic version of furuta_acados_create which allows to use a different number of shooting intervals than
 * the number used for code generation. If new_time_steps=NULL and n_time_steps matches the number used for code
 * generation, the time-steps from code generation is used.
 */
ACADOS_SYMBOL_EXPORT int furuta_acados_create_with_discretization(furuta_solver_capsule * capsule, int n_time_steps, double* new_time_steps);
/**
 * Update the time step vector. Number N must be identical to the currently set number of shooting nodes in the
 * nlp_solver_plan. Returns 0 if no error occurred and a otherwise a value other than 0.
 */
ACADOS_SYMBOL_EXPORT int furuta_acados_update_time_steps(furuta_solver_capsule * capsule, int N, double* new_time_steps);
/**
 * This function is used for updating an already initialized solver with a different number of qp_cond_N.
 */
ACADOS_SYMBOL_EXPORT int furuta_acados_update_qp_solver_cond_N(furuta_solver_capsule * capsule, int qp_solver_cond_N);
ACADOS_SYMBOL_EXPORT int furuta_acados_update_params(furuta_solver_capsule * capsule, int stage, double *value, int np);
ACADOS_SYMBOL_EXPORT int furuta_acados_update_params_sparse(furuta_solver_capsule * capsule, int stage, int *idx, double *p, int n_update);
ACADOS_SYMBOL_EXPORT int furuta_acados_set_p_global_and_precompute_dependencies(furuta_solver_capsule* capsule, double* data, int data_len);

ACADOS_SYMBOL_EXPORT int furuta_acados_solve(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int furuta_acados_setup_qp_matrices_and_factorize(furuta_solver_capsule* capsule);



ACADOS_SYMBOL_EXPORT int furuta_acados_free(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void furuta_acados_print_stats(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int furuta_acados_custom_update(furuta_solver_capsule* capsule, double* data, int data_len);

ACADOS_SYMBOL_EXPORT ocp_nlp_in *furuta_acados_get_nlp_in(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *furuta_acados_get_nlp_out(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *furuta_acados_get_sens_out(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_solver *furuta_acados_get_nlp_solver(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_config *furuta_acados_get_nlp_config(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void *furuta_acados_get_nlp_opts(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_dims *furuta_acados_get_nlp_dims(furuta_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_plan_t *furuta_acados_get_nlp_plan(furuta_solver_capsule * capsule);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // ACADOS_SOLVER_furuta_H_
