import os

import pandas as pd
import numpy as np
import ipdb

from ps_aghf.comparison import run_batch_custom_aghf

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/025_single_param_digit/"
fn_param = "best_avg_cons_digit_obs_t_solve_025.pkl"
fp_param = os.path.join(fp_folder_params, fn_param)
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..",
                                        "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf" ) )
N = 22
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_folder_base = \
    "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_digit_025"
    
fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", 
                                                "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

num_repeats = 10
scenario_names = [
    "scenario_2",
    "scenario_4",
    "scenario_6",
    "scenario_8",
]

force_s_max = True
lam_fn = lambda scenario_name, n_repeat: \
    f"paper_seq_digit_single_param_WITH_obstacles_scenario_={scenario_name}_n_repeat={n_repeat}"
    
run_batch_custom_aghf(fp_param, fp_urdf, N, j_type, fp_folder_scenarios, num_repeats,
                          scenario_names, fp_folder_base, force_s_max, lam_fn)