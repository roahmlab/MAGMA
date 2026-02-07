import os

import pandas as pd
import numpy as np
import ipdb

from ps_aghf.comparison import custom_run_aghf

# THIS IS ONLY USED FOR THE SCALABILITY PLOT

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/best_parameters/"
list_fn_params = [
    # "scenario_name=scenario_13_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_12_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_22_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_48_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_65_no_obs_kinova_no_obs_small_gains.pkl",
]
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", 
                                        "AGHF_comparisons/urdfs/kinova.urdf" ) )

########
N = 7
########

j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
N_to_fp_urdf = {N: fp_urdf}
fp_folder_base = "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage"
fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", 
                                                    "AGHF_comparisons/kinova_saved_random_worlds" ) )

num_repeats = 10
abs_tol = 1e-4
rel_tol = 1e-4
dt_fwd = 1e-2
th_fwd = 0.05
t_total = 2.0
ns_points = int(50)
method_name = "cvode"
max_steps = int(1e8)
timeout = 60*5
method_int = "BDF"

# So that fwd simulation doesn't choose the best s, rather just uses s_max
force_s_max = True

for fn_param in list_fn_params:
    fp_param = os.path.join(fp_folder_params, fn_param)
    param_dict = pd.read_pickle(fp_param)['aghf'][0][1]
    scenario_name = param_dict['scenario_name']
    # ipdb.set_trace()
    param_dict['s_max'] = 0.1 # post grid search selection
    param_dict['best_s'] = 0.1
    # ipdb.set_trace()

    for n_repeat in range(num_repeats):
        fn_folder = f"paper_seq_kinova_no_obstacles_scenario_={scenario_name}_repeat={n_repeat}"
        custom_run_aghf(param_dict, abs_tol, rel_tol, dt_fwd, th_fwd, t_total,
                        ns_points, method_name, max_steps, timeout, method_int, fp_folder_base, 
                        fp_folder_scenarios, fn_folder, fp_urdf, j_type, N_to_fp_urdf, force_s_max)