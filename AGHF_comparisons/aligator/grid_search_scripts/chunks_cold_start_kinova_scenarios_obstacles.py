"""
Similar to kinova_from_scenarios_and_obstacles.py only that we process in `chunks`. 
In this way if the computer crashes we don't lose the progress and can also resume from the chunk where it crashed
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
from multiprocessing import Manager
import example_robot_data as erd
import aligator
import time
import shutil


from aligator_wrapper.run_urdf import gen_init_guess_from_q_traj
from aligator_wrapper.run_urdf import prepare_run
from aligator_wrapper.run_urdf import run_aligator
from aligator_wrapper.run_urdf import run_single
from aligator_wrapper.kinova_obstacles import create_callback_mp
from aligator_wrapper.kinova_obstacles import get_x0_xf_obstacles
from aligator_wrapper.kinova_obstacles import create_scenario_idx_to_IT

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
sys.path.append("/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import load_from_pickle
from ps_aghf.utils import save_to_pickle
from ps_aghf.utils import cleanup_folder

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import cleanup_folder

# Base storage folder
chunks_fn_folder = "chunks_kinova_constrained_obstacles_from_scenarios_aligator"
fp_chunks_folder = os.path.abspath( os.path.join(os.getcwd(), "storage", chunks_fn_folder))

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )

# Parameters for real run
SCENARIO_INDICES = [15, 18, 11, 22, 84, 48, 65, 80, 90, 12, 50, 13, 8]

# Big grid
# k_controller_vec = [0.0, 0.1, 1.0, 10.0]
# weight_u_vec = [1e-4, 1e-3, 1e-2]
# weight_x_vec = [1e-4, 1e-3, 0.0]
# weight_xf_vec = [1.0, 1e1]
# dt_vec = [1e-3, 1e-4]
# tol_vec = [1e-2, 1e-3, 1e-6]

# Small grid
k_controller_vec = [0.0, 0.1, 1.0, 10.0]
weight_u_vec = [1e-4, 1e-3, 1e-2]
weight_x_vec = [1e-4, 0.0]
weight_xf_vec = [1.0, 1e1]
dt_vec = [1e-3, 1e-4]
tol_vec = [1e-2, 1e-6]


# MAX_WORKERS = mp.cpu_count()
MAX_WORKERS = 1
print("Max workers: ", MAX_WORKERS)
# NOTE:
TIMEOUT = 60 * 10
# TIMEOUT = 60

MAX_THREADS_ALIGATOR = 1
MU_INIT_ALIGATOR = 0.01
MAX_ITERS_ALIGATOR = 1000
VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.QUIET

robot_name = "kinova_gen3"
robot = erd.load("kinova_gen3")
t_total = 2.0
N = 7
frame_names = [f"joint_{ii}" for ii in range(1, 8)]
THS = [0.05, 0.1]
u0 = np.zeros(N)

column_names = ["tol", "k_controller", "scenario_idx", "weight_x", "weight_u", 'weight_xf', 'dt', 'u_sq_soln', 't_solve'] + \
    [f"abs_diff_q_{ii+1}" for ii in range(N)] \
    + [f"abs_diff_qd_{ii+1}" for ii in range(N)] \
    + ["u_sq_real", "inf_norm"]


DT_INTEGRATION = 1e-3
T_EVAL_FWD = np.arange(0.0, t_total + DT_INTEGRATION, DT_INTEGRATION)

print("Starting creation of initial guesses")

scenario_idx_dt_to_IT = create_scenario_idx_to_IT(SCENARIO_INDICES, FOLDER_SCENARIOS, dt_vec, t_total, N)

print("Finished creation of initial guesses")


def run_chunk(parameter_sets, chunk_idx, _k_controller_vec):
    # create chunk folder
    fp_chunk_folder = os.path.join(fp_chunks_folder, f"chunk_{chunk_idx}")
    cleanup_folder(fp_chunk_folder)

    with Manager() as manager:
        results = manager.list()
        idx = 0
        with ProcessPool(max_workers=MAX_WORKERS) as pool:
            for param_set in parameter_sets:
                idx += 1
                w_u = param_set[0]
                w_x = param_set[1]
                w_xf = param_set[2]
                dt = param_set[3]
                scenario_idx = param_set[4]
                tol = param_set[5]
                init_xs, init_us = scenario_idx_dt_to_IT[scenario_idx][dt]
                x0, xf, obstacles = get_x0_xf_obstacles(scenario_idx, FOLDER_SCENARIOS)

                future = pool.schedule(
                    run_single,
                    args=(init_xs, init_us, u0, x0, xf, obstacles, frame_names, robot_name, dt, t_total, w_x, w_u, w_xf, tol,
                            MAX_THREADS_ALIGATOR, MU_INIT_ALIGATOR, MAX_ITERS_ALIGATOR, VERBOSE_LEVEL_ALIGATOR),
                    timeout=TIMEOUT
                )
                callback = create_callback_mp(fp_chunk_folder, scenario_idx, _k_controller_vec, w_x, w_u, w_xf, dt, robot_name, FP_URDF, T_EVAL_FWD, t_total,
                                                FOLDER_SCENARIOS, THS, tol, MU_INIT_ALIGATOR, MAX_ITERS_ALIGATOR, results, N)
                
                future.add_done_callback(callback)

                # print(f"chunk:{chunk_idx} : Finished creating all the futures: count: ", idx)

        pool.close()
        print(f"chunk_idx: {chunk_idx}: After pool close.")
        
        pool.join()
        print(f"chunk_idx: {chunk_idx}: After pool join.")

        final_results = list(results)
        df = pd.DataFrame(final_results)
        fp_df = os.path.join(fp_chunk_folder, "data_table_croco_obs.csv")
        df.to_csv(fp_df)        


# NOTE: this deletes the content without asking
time.sleep(5)
if os.path.exists(fp_chunks_folder):
    shutil.rmtree(fp_chunks_folder)
cleanup_folder(fp_chunks_folder)

all_cases_list = list(product(weight_u_vec, weight_x_vec, weight_xf_vec, dt_vec, SCENARIO_INDICES, tol_vec))

# store all_cases_list
fp_all_cases_list = os.path.join(fp_chunks_folder, "all_cases_list.pkl")
save_to_pickle(all_cases_list, fp_all_cases_list)


n_total = len(all_cases_list)
print("Total number of cases: ", n_total)

CHUNK_SIZE = 10

idx = 0
for ii in range(0, len(all_cases_list), CHUNK_SIZE):
    parameter_sets = all_cases_list[ii : ii + CHUNK_SIZE]
    run_chunk(parameter_sets, idx, k_controller_vec)
    idx += 1