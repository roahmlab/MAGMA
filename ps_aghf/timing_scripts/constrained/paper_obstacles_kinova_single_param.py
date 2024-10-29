import os

import pandas as pd
import numpy as np
import ipdb

from ps_aghf.comparison import run_batch_custom_aghf


fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param/"
fn_param = "best_avg_kinova_cons_sort_t_solve.pkl"
fp_param = os.path.join(fp_folder_params, fn_param)
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..",
                                        "AGHF_comparisons/urdfs/kinova.urdf" ) )
N = 7
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_folder_base = \
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param"
fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", 
                                                    "AGHF_comparisons/kinova_hard_obstacles" ) )
num_repeats = 10
scenario_names = [f"test_hard_{num}" for num in range(1, 11)] + \
    [f"test_easy_{num}" for num in range(1, 11)]
    
force_s_max = True
lam_fn = lambda scenario_name, n_repeat: \
    f"paper_seq_kinova_single_param_WITH_obstacles_scenario_={scenario_name}_n_repeat={n_repeat}"
    
run_batch_custom_aghf(fp_param, fp_urdf, N, j_type, fp_folder_scenarios,
                      num_repeats, scenario_names, fp_folder_base, 
                      force_s_max, lam_fn)