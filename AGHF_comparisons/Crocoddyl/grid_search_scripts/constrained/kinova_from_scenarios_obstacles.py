"""
Solve the constrained OCP of the kinova for different parameters (weight_xf, weight_x, weight_u, weight_obs, weight_obs_fin, dt, k_controller)
"""

import numpy as np
import math
import os
import ipdb
import matplotlib.pyplot as plt
import pandas as pd
from itertools import product
from scipy.io import loadmat
from scipy.io import savemat
import multiprocessing as mp
from pebble import ProcessPool
from itertools import product
from pprint import pprint

from croco_wrapper.fwd_sim import ode_fwd_integrate
from croco_wrapper.fwd_sim import get_u_curr
from croco_wrapper.fwd_sim import run_fwd_simulation_controller
from croco_wrapper.run_urdf import run_scenario_obstacles

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import load_from_pickle
from ps_aghf.utils import save_to_pickle
from ps_aghf.utils import cleanup_folder

TIMEOUT_T_SOLVE = 99_999
TIMEOUT_UNHANDLED_EXCEPTION = 88_888

def run_single(id, folder_scenarios, scenario_idx, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name, frame_names, t_total,
               fp_urdf, ths, fp_folder_storage):

    fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
    num_times = math.ceil(t_total / dt)
    # get initial and final condition
    data_scenario = loadmat(fp_mat)
    # Transpose required because of the way the c++ wrapper expects the matrix
    # obs_mat should be (n_obstacles, 4)
    q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    N = q_traj.shape[1]
    q_start = q_traj[0, :].reshape(N, 1)
    q_end = q_traj[-1, :].reshape(N, 1)
    qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
    qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
    X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')    


    X, U, t_solve = run_scenario_obstacles(fp_mat, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, robot_name, dt, t_total, alpha_log, frame_names)

    u_sq = np.sum(U**2) * dt

    # Forward simulate with controller and get actual u^2 produced by the controller
    solution, u_sq_real = run_fwd_simulation_controller(U, X, k_controller, k_controller, fp_urdf, t_total, dt, num_times, X0)

    # Get the absolute difference in the final state between the croco integrated solution and the BC
    dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )
    curr_inf_norm = np.linalg.norm(solution.y[:, -1] - Xf.squeeze(), ord=np.inf)

    res = {
        "id": id,
        "k_controller": k_controller,
        "scenario_idx": scenario_idx,
        "weight_x": weight_x,
        "weight_u": weight_u,
        "weight_xf": weight_xf,
        "weight_obs": weight_obs,
        "weight_obs_fin": weight_obs_fin,
        "alpha_log": alpha_log,
        "dt": dt,
        "u_sq_soln": u_sq,
        "t_solve": t_solve,
        "u_sq_real": u_sq_real,
        "inf_norm": curr_inf_norm,
    }

    for ii in range(N):
        res[f"abs_diff_q_{ii+1}"] = dif_fin_state[ii]
        res[f"abs_diff_qd_{ii+1}"] = dif_fin_state[N + ii]

    for ii, th in enumerate(ths):
        res[f"th_{ii+1}"] = th
        res[f"success_th_{ii+1}"] = (res["inf_norm"] <= th).astype(int)

    # store data required by matlab 
    data_mat = {
        "q_traj_fin": X[:, 0:N],
        "obs_mat": data_scenario['obs_mat_values'].astype(dtype=np.double, order='F'),
        "fp_urdf": fp_urdf,  
    }

    data_soln = {
        "X": X,
        "U": U,
        "t_solve": t_solve,
        "fwd_soln": solution,
        "u_sq": u_sq,
        "u_sq_real": u_sq_real,
        "dif_fin_state": dif_fin_state,
        "curr_inf_norm": curr_inf_norm,
    }

    # fn_base = f"kinova_constrained_id={id}-sc_idx={scenario_idx}-k_cont={k_controller}-weight_x={weight_x}" + \
    #          f"-weight_u={weight_u}-weight_xf={weight_xf}-w_obs={weight_obs}-w_obs_fin={weight_obs_fin}" + \
    #          f"alpha_log-={alpha_log}-dt={dt}-robot_name={robot_name}-frame_names={str(frame_names)}-ths={str(ths)}"
    # fn_mat = fn_base + "data_m.mat"
    # fn_soln = fn_base + "data_soln.pkl"
    # fp_mat_store = os.path.join(fp_folder_storage, fn_mat)
    # fp_soln_store = os.path.join(fp_folder_storage, fn_soln)
    
    # save_to_pickle(data_soln, fp_soln_store)
    # savemat(fp_mat_store, data_mat)

    return res, data_soln, data_mat

def create_callback_mp(fp_folder_storage, idx, scenario_idx, k_controller, weight_x, weight_u, weight_xf, 
                       weight_obs, weight_obs_fin, alpha_log, dt, robot_name, results):
    
    def task_done(future):
        fn_base = f"kinova_constrained_id={idx}-sc_idx={scenario_idx}-k_cont={k_controller}-weight_x={weight_x}" + \
                f"-weight_u={weight_u}-weight_xf={weight_xf}-w_obs={weight_obs}-w_obs_fin={weight_obs_fin}" + \
                f"alpha_log-={alpha_log}-dt={dt}-robot_name={robot_name}"
        fn_mat = fn_base + "data_m.mat"
        fn_soln = fn_base + "data_soln.pkl"
        fp_mat_store = os.path.join(fp_folder_storage, fn_mat)
        fp_soln_store = os.path.join(fp_folder_storage, fn_soln)

        try:
            res, data_soln, data_mat = future.result()
        except TimeoutError as error:
            print("Timeout was triggered.")
            res = {
                "id": id,
                "k_controller": k_controller,
                "scenario_idx": scenario_idx,
                "weight_x": weight_x,
                "weight_u": weight_u,
                "weight_xf": weight_xf,
                "weight_obs": weight_obs,
                "weight_obs_fin": weight_obs_fin,
                "alpha_log": alpha_log,
                "dt": dt,
                "t_solve": TIMEOUT_T_SOLVE,
            }
            data_soln = None
            data_mat = None 
        except Exception as error:
            print("Uncaught exception when trying to access `future.result()` raised %s" % error)
            print(error)  # traceback of the function
            res = {
                "id": id,
                "k_controller": k_controller,
                "scenario_idx": scenario_idx,
                "weight_x": weight_x,
                "weight_u": weight_u,
                "weight_xf": weight_xf,
                "weight_obs": weight_obs,
                "weight_obs_fin": weight_obs_fin,
                "alpha_log": alpha_log,
                "dt": dt,
                "t_solve": TIMEOUT_UNHANDLED_EXCEPTION,
            }
            data_soln = None
            data_mat = None

        save_to_pickle(data_soln, fp_soln_store)
        savemat(fp_mat_store, data_mat)

        res["fp_mat_store"] = fp_mat_store
        res["fp_soln_store"] = fp_soln_store

        results.append(res)

    return task_done


FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )
TIMEOUT = 60 * 5
print("mp.cpu_count(): ", mp.cpu_count())
# MAX_WORKERS = mp.cpu_count()
MAX_WORKERS = 10



# Parameters for real run
SCENARIO_INDICES = [8, 15, 18, 11, 22, 84, 48, 65, 80, 90, 101, 12, 50, 13]
k_controller_vec = [0.0, 0.1, 1.0, 10.0]
weight_u_vec = [1e-4, 1e-3, 1e-2]
weight_x_vec = [1e-4, 1e-1, 0.0]
weight_xf_vec = [1.0]
weight_obs_vec = [1e-1, 1.0]
alpha_log_vec = [1e-2, 1e-1]
dt_vec = [1e-2, 1e-3, 1e-4]
# weight_obs_fin_vec = [1.0, 1e-1]
# dt_vec = [1e-2, 1e-3, 1e-4]

# Parameters for a test run
# k_controller_vec = [0.1]
# SCENARIO_INDICES = [8, 15]
# weight_u_vec = [1e-2]
# weight_x_vec = [1e-4]
# weight_xf_vec = [1.0]
# weight_obs_vec = [1e-1]
# weight_obs_fin_vec = [1.0]
# alpha_log_vec = [1e-2]
# dt_vec = [1e-2]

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

fn_folder = "kinova_constrained_obstacles_from_scenarios"
fp_folder_storage = os.path.abspath( os.path.join(os.getcwd(), "storage", fn_folder))

# NOTE: this deletes the content without asking
cleanup_folder(fp_folder_storage)

print("Total number of cases: ", n_total)

# solve single 
# idx = 0
# scenario_idx = SCENARIO_INDICES[0]
# k_controller = 10.0
# weight_x = 1.0
# weight_u = 1.0
# weight_xf = 1e3
# weight_obs = 1e-4
# weight_obs_fin = 1e-4
# alpha_log = 1e-2
# dt = 1e-3

# res, data_soln, data_mat = run_single(idx, FOLDER_SCENARIOS, scenario_idx, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name, frame_names,
#                       t_total, FP_URDF, THS, fp_folder_storage)


# solve in parallel
results = []
with ProcessPool(max_workers=MAX_WORKERS) as pool:
    idx = 0
    for weight_u, weight_x, weight_xf, weight_obs, alpha_log, dt, k_controller, scenario_idx in \
        product(weight_u_vec, weight_x_vec, weight_xf_vec, weight_obs_vec, alpha_log_vec, dt_vec, k_controller_vec, SCENARIO_INDICES):

        weight_obs_fin = weight_obs
        future = pool.schedule(
                run_single,
                args=(idx, FOLDER_SCENARIOS, scenario_idx, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name, frame_names,
                      t_total, FP_URDF, THS, fp_folder_storage),
                timeout=TIMEOUT,
            )
        callback = create_callback_mp(fp_folder_storage, idx, scenario_idx, k_controller, weight_x, weight_u, weight_xf, 
                                      weight_obs, weight_obs_fin, alpha_log, dt, robot_name, results)
        future.add_done_callback(callback)

        idx += 1

# Wait for all tasks to complete (optional but good practice)
pool.close()
pool.join()

# Create a DataFrame from the results
df = pd.DataFrame(results)
fp_df = os.path.join(fp_folder_storage, "data_table.csv")
df.to_csv(fp_df)
ipdb.set_trace()