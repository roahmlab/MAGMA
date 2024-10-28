# for kinova iwth obstacles


import pandas as pd
import os
import ipdb
import numpy as np
from ps_aghf.comparison import get_x0_xf_q_traj
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.experiment import Experiment
from ps_aghf.aghf import PostAghf
import multiprocessing as mp
from scipy.io import loadmat
from ps_aghf.plotting import plot_data

FP_PARAM = \
    "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param"
    
fn_param_kinova = "best_avg_kinova_cons_sort_t_solve.pkl"
# fn_param_kinova = 'best_avg_kinova_cons_sort_u2.pkl'
fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", 
                                                    "AGHF_comparisons/kinova_hard_obstacles" ) )
N = 7

fp_param = os.path.join(FP_PARAM, fn_param_kinova)
data = pd.read_pickle(fp_param)['aghf']

fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf" ) )

scenario_names = [f"test_easy_{ii}" for ii in range(1, 11)]


for scenario_name in scenario_names:
    abs_tol = 1e-4
    rel_tol = 1e-4
    timeout = 200
    print_debug = False
    ns_points = int(1e2)
    run_name = "simple-run-Digit"
    method_name = "cvode"
    max_steps = 1e8
    dt = 1e-2 # for integrating the u2
    j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

    s_max = data['s_max']
    # ipdb.set_trace()
    # s_max = 0.1

    p = int( data['p'] )
    k = data['k']
    c_cons = data['c_cons']
    k_cons = data['k_cons']
    
    fp_scenario = os.path.join(fp_folder_scenarios, scenario_name + ".mat")
    data_scenario = loadmat(fp_scenario)
    X0, Xf, q_traj = get_x0_xf_q_traj(fp_folder_scenarios, scenario_name, 
                                      N)
    obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, 
                                                     order='F').T
    pset = ParameterSetActivatedSimpleSphere(p, N, X0, Xf, "test", s_max, 
                                             k, abs_tol, rel_tol, method_name,
                                             max_steps, ns_points, j_type, 
                                             fp_urdf, c_cons, k_cons, 
                                             obs_mat, scenario_name, 
                                             q_traj=q_traj)
    
    result = Experiment.run_single_static(pset=pset, timeout=timeout, 
                                            use_jacobian=True, 
                                            print_debug=False)
    print(f"Finished solving in: {result.t_solve} seconds.")

    sol = result.sol
    post_aghf = PostAghf(result) 

    action_functional_vec, vel_dif_vec, accel_dif_vec, \
        norm_dps_values_ds_vec, u_sq_vec, real_s_span, Q_mat, Qd_mat,\
            Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)

    # fp_store = os.path.abspath( 
    #     os.path.join( os.getcwd(),
    #         "paper_figures_scripts/storage_kinova_u2"))
    fp_store = os.path.abspath( 
    os.path.join( os.getcwd(),
        "paper_figures_scripts/storage_kinova_t_solve_obs"))
    fp_u2 = os.path.join(fp_store, f"u2_kinova_{scenario_name}s_max={s_max}.pdf")
    fp_act = os.path.join(fp_store, f"act_kinova_{scenario_name}_s_max={s_max}.pdf")
    color_ini = "#5577FE"
    color_end = "#1C7709"

    plot_data(real_s_span, u_sq_vec, xlabel="s", ylabel="\int ||u(t)||^2 dt", font_size=16,
            ylog=False, xlog=True, grid=True, color_ini=color_ini,
            color_end=color_end, fp=fp_u2)

    plot_data(real_s_span, action_functional_vec, xlabel="s", ylabel="{\mathcal{A}(s)}", font_size=16,
            ylog=True, xlog=True, grid=True, color_ini=color_ini,
            color_end=color_end, fp=fp_act)