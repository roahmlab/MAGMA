import numpy as np
import os

from ps_aghf.comparison import run_sequential_with_repeats
# this is used for the scalability plot
fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/best_parameters/"
list_fn_params = [
    # "pendulum_params_small_gains.pkl",
    # "scenario_name=scenario_13_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_12_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_22_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_22_no_obs_kinova_no_obs_small_gains_updated.pkl",
    # "scenario_name=scenario_48_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_65_no_obs_kinova_no_obs_small_gains.pkl",
    # "digit_step_no_obstacles_large_gains.pkl",
    # "scenario_name=scenario_13_kinova_obs_small_gains.pkl",
    # "scenario_name=scenario_12_kinova_obs_small_gains.pkl",
    # "scenario_name=scenario_22_kinova_obs_small_gains.pkl",
    # "scenario_name=scenario_48_kinova_obs_small_gains.pkl",
    # "scenario_name=scenario_65_kinova_obs_small_gains.pkl",    
    # "scenario_name=scenario_2-digit_obstacles_large_gains.pkl",
    # "scenario_name=scenario_4-digit_obstacles_large_gains.pkl",
    # "scenario_name=scenario_6-digit_obstacles_large_gains.pkl",
    # "scenario_name=scenario_8-digit_obstacles_large_gains.pkl",
]

N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}
N_to_j_type[7] = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')
N_to_j_type[22] = (2 * np.ones(shape=(22, 1))).astype(dtype=np.double, order='F')

N_to_fp_urdf = {ii: os.path.join(os.getcwd(), f"../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf") \
                for ii in range(1, 6)}
N_to_fp_urdf[7] = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )
N_to_fp_urdf[22] = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )

fp_folder_store = "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage"
N_to_fp_folder_scenarios = {
    ii: os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/pendulum_saved_worlds" ) )\
        for ii in range(1, 6)
}
N_to_fp_folder_scenarios[7] = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
N_to_fp_folder_scenarios[22] = os.path.abspath( os.path.join( os.getcwd(), "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

num_repeats = 10
rel_tol = 1e-4
abs_tol = 1e-4
stopping_criteria = "u_sq"
dt_fwd = 1e-2
th_fwd = 0.05
t_total = 2.0
ns_points = int(50)
method_name = "cvode"
max_steps = int(1e8)
timeout = 60*5
method_int = "BDF"
lam_fn = lambda scenario_name, n_repeat, N: \
    f"paper_seq_N={N}_scenario_name={scenario_name}_n_repeat={n_repeat}".replace("name=", "n=")

run_sequential_with_repeats(fp_folder_params, list_fn_params, N_to_j_type, 
                            N_to_fp_urdf, fp_folder_store, N_to_fp_folder_scenarios,
                            num_repeats, rel_tol, abs_tol, stopping_criteria, dt_fwd, 
                            th_fwd, t_total, ns_points, method_name, max_steps, timeout,
                            method_int, lam_fn, force_s_max=True)