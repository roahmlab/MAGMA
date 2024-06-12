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
from croco_wrapper.run_urdf import gen_init_guess_from_q_traj

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import load_from_pickle
from ps_aghf.utils import save_to_pickle
from ps_aghf.utils import cleanup_folder

TIMEOUT_T_SOLVE = 99_999
TIMEOUT_UNHANDLED_EXCEPTION = 88_888

def run_single(folder_scenarios, scenario_idx, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name, frame_names, t_total,
               init_xs, init_us):

    fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
    
    # get initial and final condition
    data_scenario = loadmat(fp_mat)
    obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
    n_obstacles = obstacles.shape[1]
    # Transpose required because of the way the c++ wrapper expects the matrix
    # obs_mat should be (n_obstacles, 4)
    q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    N = q_traj.shape[1]
    q_start = q_traj[0, :].reshape(N, 1)
    q_end = q_traj[-1, :].reshape(N, 1)
    qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
    qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
    x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

    # vars = [scenario_idx, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt]
    # print("vars: before ", vars)
    # print(f"dt: {dt}")
    # print("len(init_xs): ", len(init_xs))
    # print("len(init_us): ", len(init_us))

    X, U, t_solve = run_scenario_obstacles(weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, robot_name, dt, t_total, alpha_log, frame_names, init_xs, init_us,
                                        obstacles, x0, xf, n_obstacles)
    # print("vars: after ", vars)

    return X, U, t_solve

def create_callback_mp(fp_folder_storage, idx, scenario_idx, k_controller, weight_x, weight_u, weight_xf, 
                       weight_obs, weight_obs_fin, alpha_log, dt, robot_name, results, fp_urdf, t_eval_fwd, t_total,
                       folder_scenarios, ths):
    def task_done(future):
        fn_base = f"kinova_constrained_id={idx}-sc_idx={scenario_idx}-k_cont={k_controller}-weight_x={weight_x}" + \
                f"-weight_u={weight_u}-weight_xf={weight_xf}-w_obs={weight_obs}-w_obs_fin={weight_obs_fin}" + \
                f"alpha_log-={alpha_log}-dt={dt}-robot_name={robot_name}"
        fn_mat = fn_base + "data_m.mat"
        fn_soln = fn_base + "data_soln.pkl"
        fp_mat_store = os.path.join(fp_folder_storage, fn_mat)
        fp_soln_store = os.path.join(fp_folder_storage, fn_soln)
        num_times = math.ceil(t_total / dt)


        fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
        # get initial and final condition
        data_scenario = loadmat(fp_mat)
        obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
        n_obstacles = obstacles.shape[1]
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

        try:
            X, U, t_solve = future.result()
        except TimeoutError as error:
            print("Timeout was triggered.")
            X = None
            t_solve = TIMEOUT_T_SOLVE
            data_soln = None
            data_mat = None
        except Exception as error:
            print("Uncaught exception when trying to access `future.result()` raised %s" % error)
            print(error)  # traceback of the function
            print("scenario_idx: ", scenario_idx)
            print("k_controller: ", k_controller)
            print("weight_x: ", weight_x)
            print("weight_u: ", weight_u)
            print("weight_xf: ", weight_xf)
            print("weight_obs: ", weight_obs)
            print("weight_obs_fin: ", weight_obs_fin)
            print("alpha_log: ", alpha_log)
            print("dt: ", dt)
            
            X = None
            t_solve = TIMEOUT_UNHANDLED_EXCEPTION
            data_soln = None
            data_mat = None            
        
        if X is None:
            res = {
                "id": idx,
                "k_controller": k_controller,
                "scenario_idx": scenario_idx,
                "weight_x": weight_x,
                "weight_u": weight_u,
                "weight_xf": weight_xf,
                "weight_obs": weight_obs,
                "weight_obs_fin": weight_obs_fin,
                "alpha_log": alpha_log,
                "dt": dt,
                "t_solve": t_solve,
            }
        else:
            # Means we didn't timeout or an unhandle exception wasn't raised
            u_sq = np.sum(U**2) * dt

            # Forward simulate with controller and get actual u^2 produced by the controller
            solution, u_sq_real = run_fwd_simulation_controller(U, X, k_controller, k_controller, fp_urdf, t_total, dt, num_times, X0, t_eval_fwd)

            # Get the absolute difference in the final state between the croco integrated solution and the BC
            dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )
            curr_inf_norm = np.linalg.norm(solution.y[:, -1] - Xf.squeeze(), ord=np.inf)

            res = {
                "id": idx,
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
                "q_traj_soln": X[:, 0:N],
                "q_traj_fwd": solution.y[0:N, :],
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
            ####
                
        if data_soln is not None:
            save_to_pickle(data_soln, fp_soln_store)
        
        if data_mat is not None:
            savemat(fp_mat_store, data_mat)

        res["fp_mat_store"] = fp_mat_store
        res["fp_soln_store"] = fp_soln_store

        results.append(res)

    return task_done


        

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )
TIMEOUT = 60 * 5

# NOTE: CHANGE FOR A REAL RUN
# TIMEOUT = 10.0


#print("mp.cpu_count(): ", mp.cpu_count())
# MAX_WORKERS = mp.cpu_count() - 10

# NOTE: comment for a real run, unless croco is not thread safe
MAX_WORKERS = 1

print("MAX_WORKERS: ", MAX_WORKERS)

# Parameters for real run
# SCENARIO_INDICES = [8, 15, 18, 11, 22, 84, 48, 65, 80, 90, 101, 12, 50, 13]
# k_controller_vec = [0.0, 0.1, 1.0, 10.0]
# weight_u_vec = [1e-4, 1e-3, 1e-2]
# weight_x_vec = [1e-4, 1e-1, 0.0]
# weight_xf_vec = [1.0]
# weight_obs_vec = [1e-1, 1.0, 1e1]
# alpha_log_vec = [1e-2, 1e-1]
# dt_vec = [1e-2, 1e-3, 1e-4]

# Parameters for a single scenario
SCENARIO_INDICES = [8]
k_controller_vec = [0.0, 0.1, 1.0, 10.0]
weight_u_vec = [1e-4, 1e-3, 1e-2]
weight_x_vec = [1e-4, 1e-1, 0.0]
weight_xf_vec = [1.0]
weight_obs_vec = [1e-1, 1.0, 1e1]
alpha_log_vec = [1e-2, 1e-1]
dt_vec = [1e-2, 1e-3, 1e-4]

# NOTE: parameters w hile debugging
# SCENARIO_INDICES = [8]
# k_controller_vec = [10.0]
# weight_u_vec = [1e-4]
# weight_x_vec = [1e-4]
# weight_xf_vec = [1.0]
# weight_obs_vec = [1e-1, 1.0, 1e1]
# alpha_log_vec = [1e-2, 1e-1]
# dt_vec = [1e-2]

# NOTE: Parameters for a test run
# SCENARIO_INDICES = [11]
# k_controller_vec = [10.0]
# weight_x_vec = [0.0001]
# weight_u_vec = [0.0001]
# weight_xf_vec = [1.0]
# weight_obs_vec = [0.1]
# alpha_log_vec = [0.01]
# dt_vec = [0.01]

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

DT_INTEGRATION = 1e-3
T_EVAL_FWD = np.arange(0.0, t_total + DT_INTEGRATION, DT_INTEGRATION)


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
fp_df = os.path.join(fp_folder_storage, "data_table_croco_obs.csv")
df.to_csv(fp_df)



