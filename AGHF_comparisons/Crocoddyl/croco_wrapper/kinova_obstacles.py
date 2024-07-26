"""
NOTE:
Currently crocoddyl doesn't work with multiprocessing because of a weird race condition.
Potential solutions:
- Compile crocoddyl without multithreading(c++) support.

For now: run with ONLY 1 (one) worker.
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

"""
NOTE: The name of the script kinova_obstacles.py is misleading. This code is written for a general articulated robotic system.
"""

TIMEOUT_T_SOLVE = 99_999
TIMEOUT_UNHANDLED_EXCEPTION = 88_888

def run_single(folder_scenarios, scenario_name, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name, frame_names, t_total,
               init_xs, init_us):

    fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
    
    # get initial and final condition
    data_scenario = loadmat(fp_mat)

    obstacles = data_scenario.get('obs_mat_values')
    if obstacles is None:
        n_obstacles = 0
    else:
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

def get_fn_base(idx, scenario_name, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name):
        return f"kinova_constrained_id={idx}-sc_idx={scenario_name}-k_cont={k_controller}-weight_x={weight_x}" + \
                f"-weight_u={weight_u}-weight_xf={weight_xf}-w_obs={weight_obs}-w_obs_fin={weight_obs_fin}" + \
                f"alpha_log-={alpha_log}-dt={dt}-robot_name={robot_name}"    

# NOTE: 
"""
uSE `create_callback_store_opt_result` INSTEAD!!
"""
# def create_callback_mp(fp_folder_storage, idx, scenario_name, k_controller, weight_x, weight_u, weight_xf, 
#                        weight_obs, weight_obs_fin, alpha_log, dt, robot_name, results, fp_urdf, t_eval_fwd, t_total,
#                        folder_scenarios, ths):

#     def task_done(future):
#         fn_base = get_fn_base(idx, scenario_name, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt, robot_name)
#         fn_mat = fn_base + "data_m.mat"
#         fn_soln = fn_base + "data_soln.pkl"
#         fp_mat_store = os.path.join(fp_folder_storage, fn_mat)
#         fp_soln_store = os.path.join(fp_folder_storage, fn_soln)
#         num_times = math.ceil(t_total / dt)


#         fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
#         # get initial and final condition
#         data_scenario = loadmat(fp_mat)


#         obstacles = data_scenario.get('obs_mat_values')
#         if obstacles is None:
#             n_obstacles = 0
#         else:
#             obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
#             n_obstacles = obstacles.shape[1]

#         # Transpose required because of the way the c++ wrapper expects the matrix
#         # obs_mat should be (n_obstacles, 4)
#         q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
#         N = q_traj.shape[1]
#         q_start = q_traj[0, :].reshape(N, 1)
#         q_end = q_traj[-1, :].reshape(N, 1)
#         qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
#         qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
#         X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
#         Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')           

#         try:
#             X, U, t_solve = future.result()
#         except TimeoutError as error:
#             print("Timeout was triggered.")
#             X = None
#             t_solve = TIMEOUT_T_SOLVE
#             data_soln = None
#             data_mat = None
#         except Exception as error:
#             print("Uncaught exception when trying to access `future.result()` raised %s" % error)
#             print(error)  # traceback of the function
#             print("scenario_name: ", scenario_name)
#             print("k_controller: ", k_controller)
#             print("weight_x: ", weight_x)
#             print("weight_u: ", weight_u)
#             print("weight_xf: ", weight_xf)
#             print("weight_obs: ", weight_obs)
#             print("weight_obs_fin: ", weight_obs_fin)
#             print("alpha_log: ", alpha_log)
#             print("dt: ", dt)
            
#             X = None
#             t_solve = TIMEOUT_UNHANDLED_EXCEPTION
#             data_soln = None
#             data_mat = None            
        
#         if X is None:
#             res = {
#                 "id": idx,
#                 "k_controller": k_controller,
#                 "scenario_name": scenario_name,
#                 "weight_x": weight_x,
#                 "weight_u": weight_u,
#                 "weight_xf": weight_xf,
#                 "weight_obs": weight_obs,
#                 "weight_obs_fin": weight_obs_fin,
#                 "alpha_log": alpha_log,
#                 "dt": dt,
#                 "t_solve": t_solve,
#             }
#         else:
#             # Means we didn't timeout or an unhandle exception wasn't raised
#             u_sq = np.sum(U**2) * dt

#             # Forward simulate with controller and get actual u^2 produced by the controller
#             solution, u_sq_real = run_fwd_simulation_controller(U, X, k_controller, k_controller, fp_urdf, t_total, dt, num_times, X0, t_eval_fwd)

#             # Get the absolute difference in the final state between the croco integrated solution and the BC
#             dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )
#             curr_inf_norm = np.linalg.norm(solution.y[:, -1] - Xf.squeeze(), ord=np.inf)

#             # compute inf norm of position, first N states are positions
#             inf_norm_pos = np.linalg.norm(solution.y[:N, -1] - Xf.squeeze()[:N], ord=np.inf)
#             inf_norm_vel = np.linalg.norm(solution.y[N:, -1] - Xf.squeeze()[N:], ord=np.inf)

#             res = {
#                 "id": idx,
#                 "k_controller": k_controller,
#                 "scenario_name": scenario_name,
#                 "weight_x": weight_x,
#                 "weight_u": weight_u,
#                 "weight_xf": weight_xf,
#                 "weight_obs": weight_obs,
#                 "weight_obs_fin": weight_obs_fin,
#                 "alpha_log": alpha_log,
#                 "dt": dt,
#                 "u_sq_soln": u_sq,
#                 "t_solve": t_solve,
#                 "u_sq_real": u_sq_real,
#                 "inf_norm": curr_inf_norm,
#                 "inf_norm_pos": inf_norm_pos,
#                 "inf_norm_vel": inf_norm_vel,
#             }

#             for ii in range(N):
#                 res[f"abs_diff_q_{ii+1}"] = dif_fin_state[ii]
#                 res[f"abs_diff_qd_{ii+1}"] = dif_fin_state[N + ii]

#             for ii, th in enumerate(ths):
#                 res[f"th_{ii+1}"] = th
#                 res[f"success_th_{ii+1}"] = (res["inf_norm"] <= th).astype(int)
#                 res[f"success_th_pos{ii+1}"] = (res["inf_norm_pos"] <= th).astype(int)
#                 res[f"success_th_vel{ii+1}"] = (res["inf_norm_vel"] <= th).astype(int)


#             # store data required by matlab 
#             if obstacles:
#                 data_mat = {
#                     "q_traj_soln": X[:, 0:N],
#                     "q_traj_fwd": solution.y[0:N, :],
#                     "obs_mat": obstacles,
#                     "fp_urdf": fp_urdf,  
#                 }
#             else:
#                 data_mat = {
#                     "q_traj_soln": X[:, 0:N],
#                     "q_traj_fwd": solution.y[0:N, :],
#                     "fp_urdf": fp_urdf,  
#                 }                

#             data_soln = {
#                 "X": X,
#                 "U": U,
#                 "t_solve": t_solve,
#                 "fwd_soln": solution,
#                 "u_sq": u_sq,
#                 "u_sq_real": u_sq_real,
#                 "dif_fin_state": dif_fin_state,
#                 "curr_inf_norm": curr_inf_norm,
#                 "inf_norm_pos": inf_norm_pos,
#                 "inf_norm_vel": inf_norm_vel,                
#             }            
#             ####
                
#         if data_soln is not None:
#             save_to_pickle(data_soln, fp_soln_store)
        
#         if data_mat is not None:
#             savemat(fp_mat_store, data_mat)

#         res["fp_mat_store"] = fp_mat_store
#         res["fp_soln_store"] = fp_soln_store

#         results.append(res)

#     return task_done

def create_callback_store_opt_result(fp_folder_storage, idx, scenario_name, k_controller_vec, weight_x, weight_u, weight_xf, 
                                     weight_obs, weight_obs_fin, alpha_log, dt_croco, robot_name, folder_scenarios):
    """
    Similar to `create_callback_mp` only that we do not do the forward simulation.
    """
    def task_done(future):

        for k_controller in k_controller_vec:
            fn_base = get_fn_base(idx, scenario_name, k_controller, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, alpha_log, dt_croco, robot_name)
            fn_soln = "croco_res_" +  fn_base + "data_soln.pkl"
            fp_soln_store = os.path.join(fp_folder_storage, fn_soln)


            fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
            # get initial and final condition
            data_scenario = loadmat(fp_mat)


            obstacles = data_scenario.get('obs_mat_values')
            if obstacles is None:
                n_obstacles = 0
            else:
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
                print("scenario_name: ", scenario_name)
                print("k_controller: ", k_controller)
                print("weight_x: ", weight_x)
                print("weight_u: ", weight_u)
                print("weight_xf: ", weight_xf)
                print("weight_obs: ", weight_obs)
                print("weight_obs_fin: ", weight_obs_fin)
                print("alpha_log: ", alpha_log)
                print("dt_croco: ", dt_croco)
                
                X = None
                t_solve = TIMEOUT_UNHANDLED_EXCEPTION
                data_soln = None
            
            if X is None:
                data_soln = {
                    "success": 0,
                    "idx": idx,
                    "k_controller": k_controller,
                    "scenario_name": scenario_name,
                    "weight_x": weight_x,
                    "weight_u": weight_u,
                    "weight_xf": weight_xf,
                    "weight_obs": weight_obs,
                    "weight_obs_fin": weight_obs_fin,
                    "alpha_log": alpha_log,
                    "dt_croco": dt_croco,
                    "t_solve": t_solve,
                    "n_obstacles": n_obstacles,
                    "obstacles": obstacles,      
                }

            else:
                # Means we didn't timeout or an unhandle exception wasn't raised
                u_sq = np.sum(U**2) * dt_croco

                data_soln = {
                    "success": 1,
                    "X": X,
                    "X0": X0,
                    "Xf": Xf,
                    "U": U,
                    "t_solve": t_solve,
                    "k_controller": k_controller,
                    "u_sq_soln": u_sq,
                    "dt_croco": dt_croco,
                    "idx": idx,
                    "scenario_name": scenario_name,
                    "weight_x": weight_x,
                    "weight_u": weight_u,
                    "weight_xf": weight_xf,
                    "weight_obs": weight_obs,
                    "weight_obs_fin": weight_obs_fin,
                    "alpha_log": alpha_log,          
                    "fp_soln_store": fp_soln_store,
                    "n_obstacles": n_obstacles,
                    "fn_base": fn_base,
                    "obstacles": obstacles,
                }            
                    
            if data_soln is not None:
                save_to_pickle(data_soln, fp_soln_store)

    return task_done