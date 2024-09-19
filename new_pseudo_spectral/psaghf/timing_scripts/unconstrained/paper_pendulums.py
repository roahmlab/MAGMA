import os

import pandas as pd
import numpy as np
import ipdb

from ps_aghf.comparison import custom_run_aghf

fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"
fp_params = os.path.join(fp_folder_params, "pendulum_params_small_gains.pkl")
best_aghf = pd.read_pickle(fp_params)['aghf']

N_to_fp_urdf = {ii: os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf") \
                for ii in range(1, 6)}
N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}
fp_folder_base = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage"
fp_folder_scenarios = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/pendulum_saved_worlds" ) )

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

for N, param_dict in best_aghf:
    fp_urdf = N_to_fp_urdf[N]
    j_type = N_to_j_type[N]
    for n_repeat in range(num_repeats):
        fn_folder = f"paper_seq_swingup_n_links={N}_repeat={n_repeat}"
        custom_run_aghf(param_dict, abs_tol, rel_tol, stopping_criteria, dt_fwd, th_fwd, t_total, ns_points,
            method_name, max_steps, timeout, method_int, fp_folder_base, fp_folder_scenarios, fn_folder, fp_urdf,
            j_type, N, N_to_fp_urdf)