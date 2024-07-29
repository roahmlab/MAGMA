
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

from aligator_wrapper.run_urdf import gen_init_guess_from_q_traj
from aligator_wrapper.run_urdf import prepare_run
from aligator_wrapper.run_urdf import run_aligator
from aligator_wrapper.run_urdf import run_single

from aligator_wrapper.kinova_obstacles import create_callback_mp
from aligator_wrapper.kinova_obstacles import get_x0_xf_obstacles
from aligator_wrapper.kinova_obstacles import generate_scenario_name_dt_to_IT

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import cleanup_folder


# Storage folder
fn_folder = "kinova_constrained_obstacles_from_scenarios_alig"
fp_folder_storage = os.path.abspath( os.path.join(os.getcwd(), "storage", fn_folder))

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )


# Parameters for real run
# SCENARIO_INDICES = [15, 18, 11, 22, 84, 48, 65, 80, 90, 12, 50, 13, 8]
# INDICES = [0]
# k_controller_vec = [0.0, 0.1, 1.0, 10.0]
# weight_u_vec = [1e-4, 1e-3, 1e-2]
# weight_x_vec = [1e-4, 1e-3, 0.0]
# weight_xf_vec = [1.0, 1e1]
# dt_vec = [1e-3, 1e-4]
# tol_vec = [1e-2, 1e-3, 1e-6]
# # MAX_WORKERS = mp.cpu_count()
# MAX_WORKERS = 50
# print("Max workers: ", MAX_WORKERS)



# Parameters for real run
# SCENARIO_INDICES = [15, 18, 11, 22, 84, 48, 65, 80, 90, 12, 50, 13, 8]
SCENARIO_NAMES = ['scenario_15']
SCENARIO_INDICES = [15]
INDICES = [0]
k_controller_vec = [10.0]
weight_u_vec = [1e-4]
weight_x_vec = [1e-4]
weight_xf_vec = [1.0]
dt_vec = [1e-4]
tol_vec = [1e-2]
# MAX_WORKERS = mp.cpu_count()
MAX_WORKERS = 1
print("Max workers: ", MAX_WORKERS)

# TIMEOUT = 60 * 10
TIMEOUT = 10

# NOTE: Parameters for test run
# SCENARIO_INDICES = [8]
# k_controller_vec = [0.0, 0.1, 1.0, 10.0]
# weight_u_vec = [1e-4, 1e-3, 1e-2]
# weight_x_vec = [1e-4, 1e-3, 0.0]
# weight_xf_vec = [1.0, 1e1]
# dt_vec = [1e-3, 1e-4]
# k_controller_vec = [10]
# weight_u_vec = [1e-3]
# weight_x_vec = [1e-3]
# weight_xf_vec = [1.0]
# tol_vec = [1e-2, 1e-3]
# TIMEOUT = 60 * 5
# dt_vec = [1e-3]
# MAX_WORKERS = 15

# TOL_ALIGATOR = 1e-6
MAX_THREADS_ALIGATOR = 1
MU_INIT_ALIGATOR = 0.01
MAX_ITERS_ALIGATOR = 1000
# VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.QUIET
VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.VERBOSE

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

n_total = len(list(product(weight_u_vec, weight_x_vec, weight_xf_vec, dt_vec, k_controller_vec, SCENARIO_NAMES, tol_vec)))

# NOTE: this deletes the content without asking
# cleanup_folder(fp_folder_storage)

print("Total number of cases: ", n_total)

DT_INTEGRATION = 1e-3
T_EVAL_FWD = np.arange(0.0, t_total + DT_INTEGRATION, DT_INTEGRATION)

print("Starting creation of initial guesses")

# scenario_idx_dt_to_IT = create_scenario_idx_to_IT(SCENARIO_INDICES, FOLDER_SCENARIOS, dt_vec, t_total, N)
scenario_name_dt_to_IT = generate_scenario_name_dt_to_IT(SCENARIO_NAMES, FOLDER_SCENARIOS, dt_vec, t_total, N)
print("Finished creation of initial guesses")



# solve in parallel
# results = []

parallel = False



with Manager() as manager:

    results = manager.list()
    idx = 0

    if parallel: 
        with ProcessPool(max_workers=MAX_WORKERS) as pool:
            for w_u, w_x, w_xf, dt, k_controller, scenario_name, tol in product(weight_u_vec, weight_x_vec, weight_xf_vec, dt_vec, k_controller_vec, SCENARIO_NAMES, tol_vec):
                idx += 1
                init_xs, init_us = scenario_name_dt_to_IT[scenario_name][dt]
                x0, xf, obstacles = get_x0_xf_obstacles(scenario_name, FOLDER_SCENARIOS)
                future = pool.schedule(
                    run_single,
                    args=(init_xs, init_us, u0, x0, xf, obstacles, frame_names, robot_name, dt, t_total, w_x, w_u, w_xf, tol,
                            MAX_THREADS_ALIGATOR, MU_INIT_ALIGATOR, MAX_ITERS_ALIGATOR, VERBOSE_LEVEL_ALIGATOR),
                    timeout=TIMEOUT
                )


                # fp_folder_storage, scenario_idx, _k_controller_vec, w_x, w_u, w_xf, dt, robot_name, fp_urdf, t_eval_fwd, t_total,
                #                     folder_scenarios, ths, tol, mu_init, max_iters, results, N
                callback = create_callback_mp(fp_folder_storage, scenario_name, k_controller, w_x, w_u, w_xf, dt, robot_name, FP_URDF, T_EVAL_FWD, t_total,
                                                FOLDER_SCENARIOS, THS, tol, MU_INIT_ALIGATOR, MAX_ITERS_ALIGATOR, results, N)
                future.add_done_callback(callback)

            print("Finished creating all the futures: count: ", idx)

        pool.close()
        print("After pool close.")

        pool.join()
        print("After pool join.")
    
    else:
        for w_u, w_x, w_xf, dt, k_controller, scenario_name, tol in product(weight_u_vec, weight_x_vec, weight_xf_vec, dt_vec, k_controller_vec, SCENARIO_NAMES, tol_vec):
            idx += 1
            init_xs, init_us = scenario_name_dt_to_IT[scenario_name][dt]
            x0, xf, obstacles = get_x0_xf_obstacles(scenario_name, FOLDER_SCENARIOS)
            run_single(init_xs, init_us, u0, x0, xf, obstacles, frame_names, robot_name, dt, t_total, w_x, w_u, w_xf, tol,
                            MAX_THREADS_ALIGATOR, MU_INIT_ALIGATOR, MAX_ITERS_ALIGATOR, VERBOSE_LEVEL_ALIGATOR)

    # final_results = list(results)
    # df = pd.DataFrame(final_results)
    # fp_df = os.path.join(fp_folder_storage, "data_table_croco_obs.csv")
    # df.to_csv(fp_df)


