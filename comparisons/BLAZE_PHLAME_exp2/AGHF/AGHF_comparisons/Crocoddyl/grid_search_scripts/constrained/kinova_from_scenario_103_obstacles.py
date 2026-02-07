"""
Solve only for scenario 103
"""

import numpy as np
import math
import os
import ipdb
import matplotlib.pyplot as plt
import pandas as pd
from itertools import product
from scipy.io import loadmat
import multiprocessing as mp
from pebble import ProcessPool
from itertools import product

from croco_wrapper.run_urdf import gen_init_guess_from_q_traj

from croco_wrapper.kinova_obstacles import create_callback_mp
from croco_wrapper.kinova_obstacles import run_single

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import cleanup_folder


FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )
TIMEOUT = 1

MAX_WORKERS = 1

print("MAX_WORKERS: ", MAX_WORKERS)

# Parameters for real run
SCENARIO_INDICES = [103]
k_controller_vec = [10.0]
weight_u_vec = [1e-4, 1e-3, 1e-2]
weight_x_vec = [1e-4, 0.0]
weight_xf_vec = [1.0]
weight_obs_vec = [1e-4, 1e-1, 1, 10] 
alpha_log_vec = [1e-2, 1e-1]
# dt_vec = [1e-2, 1e-3, 1e-4]
dt_vec = [1e-4]


robot_name = "kinova_gen3"
t_total = 2.0
N = 7
frame_names = [f"joint_{ii}" for ii in range(1, 8)]
THS = [0.05, 0.1]

column_names = ["k_controller", "scenario_idx", "weight_x", "weight_u", 'weight_xf',"weight_obs", "weight_obs_fin", "alpha_log", 'dt', 'u_sq_soln', 't_solve'] + \
    [f"abs_diff_q_{ii+1}" for ii in range(N)] \
    + [f"abs_diff_qd_{ii+1}" for ii in range(N)] \
    + ["u_sq_real", "inf_norm"]

n_total = len(list(product(weight_u_vec, weight_x_vec, weight_xf_vec, weight_obs_vec, alpha_log_vec, dt_vec, k_controller_vec, SCENARIO_INDICES)))

fn_folder = "kinova_scenario_103_with_obstacles"
fp_folder_storage = os.path.abspath( os.path.join(os.getcwd(), "storage", fn_folder))

# NOTE: this deletes the content without asking
cleanup_folder(fp_folder_storage)

print("Total number of cases: ", n_total)

DT_INTEGRATION = 1e-2
T_EVAL_FWD = np.arange(0.0, t_total + DT_INTEGRATION, DT_INTEGRATION)


# for each scenario find the initial trajectory
print("Starting creation of initial guesses")

# for each scenario find the initial trajectory
print("Starting creation of initial guesses")

scenario_idx_dt_to_IT = {scenario_idx: {} for scenario_idx in SCENARIO_INDICES}
for scenario_idx in SCENARIO_INDICES:
    for dt in dt_vec:
        fp_mat = os.path.join(FOLDER_SCENARIOS, f"scenario_{scenario_idx}.mat")
        data_scenario = loadmat(fp_mat)
        obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
        n_obstacles = obstacles.shape[1]
        q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
        N = q_traj.shape[1]
        q_start = q_traj[0, :].reshape(N, 1)
        q_end = q_traj[-1, :].reshape(N, 1)
        qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
        qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
        num_times = math.ceil(t_total / dt)
        init_xs, init_us = gen_init_guess_from_q_traj(q_traj, N, num_times, x0, xf)

        scenario_idx_dt_to_IT[scenario_idx][dt] = (init_xs, init_us)

print("Finished creation of initial guesses")

# solve in parallel
results = []
with ProcessPool(max_workers=MAX_WORKERS) as pool:
    idx = 0
    for weight_u, weight_x, weight_xf, weight_obs, alpha_log, dt, k_controller, scenario_idx in \
        product(weight_u_vec, weight_x_vec, weight_xf_vec, weight_obs_vec, alpha_log_vec, dt_vec, k_controller_vec, SCENARIO_INDICES):

        weight_obs_fin = weight_obs

        init_xs, init_us = scenario_idx_dt_to_IT[scenario_idx][dt]
        future = pool.schedule(
            run_single,
            args=(FOLDER_SCENARIOS, scenario_idx, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, 
                  alpha_log, dt, robot_name, frame_names, t_total, init_xs, init_us),
            timeout=TIMEOUT,
        )
        callback = create_callback_mp(fp_folder_storage, idx, scenario_idx, k_controller, weight_x, weight_u,
                                      weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name, results,
                                      FP_URDF, T_EVAL_FWD, t_total, FOLDER_SCENARIOS, THS)
        future.add_done_callback(callback)
    
        idx += 1

pool.close()
pool.join()

# Create a DataFrame from the results
# ipdb.set_trace()

df = pd.DataFrame(results)
fp_df = os.path.join(fp_folder_storage, "data_table_croco_obs_scenario_103.csv")
df.to_csv(fp_df)