import os

import pandas as pd
import numpy as np
import ipdb

from ps_aghf.comparison import custom_run_aghf

fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

list_fn_params = [
    "digit_step_no_obstacles_large_gains.pkl",
]

fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
N = 22
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
N_to_fp_urdf = {N : fp_urdf}
fp_folder_base = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage"
fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

num_repeats = 10
abs_tol = 1e-4
rel_tol = 1e-4
stopping_criteria = "u_sq"
dt_fwd = 1e-2
th_fwd = 0.05
t_total = 2.0
ns_points = int(50)
method_name = "cvode"
max_steps = int(1e8)
timeout = 60*5
method_int = "BDF"

for fn_param in list_fn_params:
    fp_param = os.path.join(fp_folder_params, fn_param)
    param_dict = pd.read_pickle(fp_param)['aghf'][0][1]
    scenario_name = param_dict['scenario_name']
        
    for n_repeat in range(num_repeats):
        fn_folder = f"paper_seq_digit_no_obstacles_scenario_={scenario_name}_repeat={n_repeat}"
        custom_run_aghf(param_dict, abs_tol, rel_tol, stopping_criteria, dt_fwd, th_fwd, t_total, ns_points,
            method_name, max_steps, timeout, method_int, fp_folder_base, fp_folder_scenarios, fn_folder, fp_urdf,
            j_type, N, N_to_fp_urdf)