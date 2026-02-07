import os

import pandas as pd
import numpy as np
import ipdb

from ps_aghf.comparison import run_batch_custom_aghf


fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param/"
fn_param = "best_avg_kinova_unc_sort_t_solve.pkl"
fp_param = os.path.join(fp_folder_params, fn_param)

fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..",
                                        "AGHF_comparisons/urdfs/kinova.urdf" ) )

N = 7
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_folder_base = \
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param"

fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", 
                                                    "AGHF_comparisons/kinova_saved_random_worlds" ) )

num_repeats = 10
scenario_names = [
    'scenario_12_no_obs', 
    'scenario_22_no_obs', 
    'scenario_48_no_obs',
    'scenario_65_no_obs', 
    'scenario_13_no_obs',
    'scenario_19_no_obs', 
    'scenario_29_no_obs', 
    'scenario_56_no_obs',
    'scenario_75_no_obs', 
    'scenario_26_no_obs',
]
force_s_max = True
lam_fn = lambda scenario_name, n_repeat: \
    f"paper_seq_kinova_single_param_no_obstacles_scenario_={scenario_name}_n_repeat={n_repeat}"

run_batch_custom_aghf(fp_param, fp_urdf, N, j_type, fp_folder_scenarios, num_repeats,
                          scenario_names, fp_folder_base, force_s_max, lam_fn)
