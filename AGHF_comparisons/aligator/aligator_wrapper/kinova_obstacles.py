# This might be the wrong way to do this
# TODO: handle imports better
import sys
sys.path.append("/home/cesarramos/repos/AGHF/AGHF_comparisons")
sys.path.append("/home/cesarch/repos/AGHF/AGHF_comparisons")
from common.fwd_sim import run_fwd_simulation_controller
from common.fwd_sim import ode_fwd_integrate
from common.fwd_sim import get_u_curr
from aligator_wrapper.run_urdf import gen_init_guess_from_q_traj
from aligator_wrapper.run_urdf import SphereObstacle


# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
sys.path.append("/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import load_from_pickle
from ps_aghf.utils import save_to_pickle
from ps_aghf.utils import cleanup_folder

import numpy as np
import math
import os
from scipy.io import loadmat
from scipy.io import savemat
from itertools import product

"""
NOTE: The name of this file is inaccurate. This code works for any robot.
"""

TIMEOUT_T_SOLVE = 99_999
TIMEOUT_UNHANDLED_EXCEPTION = 88_888

def get_x0_xf_obstacles(scenario_name, folder_scenarios):
    fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
    data_scenario = loadmat(fp_mat)

    if data_scenario.get('obs_mat_values') is not None:
        obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
        n_obstacles = obstacles.shape[1]
    else:
        n_obstacles = 0
        obstacles = None

    q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    N = q_traj.shape[1]
    q_start = q_traj[0, :].reshape(N, 1)
    q_end = q_traj[-1, :].reshape(N, 1)
    qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
    qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

    x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
    return x0, xf, obstacles

# def create_scenario_idx_to_IT(scenario_indices, folder_scenarios, dt_vec, t_total, N):
#     scenario_idx_dt_to_IT = {scenario_idx: {} for scenario_idx in scenario_indices}
#     for scenario_idx in scenario_indices:
#         for dt in dt_vec:
#             fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
#             data_scenario = loadmat(fp_mat)
#             x0, xf, _ = get_x0_xf_obstacles(scenario_idx, folder_scenarios)
#             q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
#             num_times = math.ceil(t_total / dt)
#             init_xs, init_us = gen_init_guess_from_q_traj(q_traj, N, num_times, x0, xf)

#             scenario_idx_dt_to_IT[scenario_idx][dt] = (init_xs, init_us)
#     return scenario_idx_dt_to_IT

def generate_scenario_name_dt_to_IT(scenario_names, folder_scenarios, dt_vec, t_total, N):
    # Literal copy from croco_wrapper
    scenario_name_dt_to_IT = {scenario_idx: {} for scenario_idx in scenario_names}
    for scenario_name in scenario_names:
        for dt in dt_vec:
            fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
            data_scenario = loadmat(fp_mat)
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
            scenario_name_dt_to_IT[scenario_name][dt] = (init_xs, init_us)
    return scenario_name_dt_to_IT
    
# very similar to croco_wrapper
def get_fn_base(idx, scenario_name, k_p, k_v, weight_x, weight_u, weight_xf, dt, robot_name, tol, mu_init, max_iters):
        return f"kinova_constrained_idx={idx}-sc_name={scenario_name}-k_p={k_p}-k_v={k_v}-weight_x={weight_x}" + \
                f"-weight_u={weight_u}-weight_xf={weight_xf}-dt={dt}-robot_name={robot_name}" + \
                f"-tol={tol}-mu_init={mu_init}-max_iters={max_iters}"

# def create_callback_mp(fp_folder_storage, scenario_idx, _k_controller_vec, w_x, w_u, w_xf, dt, robot_name, fp_urdf, t_eval_fwd, t_total,
#                        folder_scenarios, ths, tol, mu_init, max_iters, results, N):
#     # Think of a way to store results, passing a list might work but not sure if it is thread safe.
    
#     def task_done(future):
#         try:
#             X, U, t_solve = future.result()
#             # print("shape X: ", X.shape)
#         except TimeoutError as error:
#             print("Timeout was triggered.")
#             X = None
#             t_solve = TIMEOUT_T_SOLVE
#             data_soln = None
#             data_mat = None            
#         except Exception as error:
#             print("Uncaught exception when trying to access `future.result()` raised %s" % error)
#             print(error)  # traceback of the function
#             print("scenario_idx: ", scenario_idx)
#             print("weight_x: ", w_x)
#             print("weight_u: ", w_u)
#             print("weight_xf: ", w_xf)
#             print("dt: ", dt)
#             X = None
#             t_solve = TIMEOUT_UNHANDLED_EXCEPTION
#             data_soln = None
#             data_mat = None


#         if X is None:
#             for k_controller in _k_controller_vec:
#                 res = {
#                     "scenario_idx": scenario_idx,
#                     "k_controller": k_controller,
#                     "weight_x": w_x,
#                     "weight_u": w_u,
#                     "weight_xf": w_xf,
#                     "dt": dt,
#                     "t_solve": t_solve,
#                     "tol": tol,
#                 }
#                 results.append(res)
#         else:
#             for k_controller in _k_controller_vec:

#                 # Update because now we pass _k_controller_vec instead of k_controller
#                 fn_base = f"kinova_constrained-sc_idx={scenario_idx}-k_cont={k_controller}-weight_x={w_x}" + \
#                         f"-weight_u={w_u}-weight_xf={w_xf}-dt={dt}-robot_name={robot_name}-tol={tol}"
#                 fn_mat = fn_base + "data_m.mat"
#                 fn_soln = fn_base + "data_soln.pkl"
#                 fn_res = fn_base + "data_res.pkl"

#                 fp_mat_store = os.path.join(fp_folder_storage, fn_mat)
#                 fp_soln_store = os.path.join(fp_folder_storage, fn_soln)
#                 fp_res_store = os.path.join(fp_folder_storage, fn_res)
#                 num_times = math.ceil(t_total / dt)

#                 fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
#                 data_scenario = loadmat(fp_mat)
#                 X0, Xf, _ = get_x0_xf_obstacles(scenario_idx, folder_scenarios)

#                 # Means we didn't timeout or an unhandle exception wasn't raised
#                 u_sq = np.sum(U**2) * dt

#                 # Forward simulate with controller and get actual u^2 produced by the controller
#                 solution, u_sq_real = run_fwd_simulation_controller(U, X, k_controller, k_controller, fp_urdf, t_total, dt, num_times, X0, t_eval_fwd)

#                 # Get the absolute difference in the final state between the croco integrated solution and the BC
#                 dif_fin_state = np.abs( solution.y[:, -1] - Xf.squeeze() )
#                 curr_inf_norm = np.linalg.norm(solution.y[:, -1] - Xf.squeeze(), ord=np.inf)

#                 res = {
#                     "k_controller": k_controller,
#                     "scenario_idx": scenario_idx,
#                     "weight_x": w_x,
#                     "weight_u": w_u,
#                     "weight_xf": w_xf,
#                     "dt": dt,
#                     "u_sq_soln": u_sq,
#                     "t_solve": t_solve,
#                     "u_sq_real": u_sq_real,
#                     "inf_norm": curr_inf_norm,
#                     "tol": tol,
#                 }

#                 for ii in range(N):
#                     res[f"abs_diff_q_{ii+1}"] = dif_fin_state[ii]
#                     res[f"abs_diff_qd_{ii+1}"] = dif_fin_state[N + ii]

#                 for ii, th in enumerate(ths):
#                     res[f"th_{ii+1}"] = th
#                     res[f"success_th_{ii+1}"] = (res["inf_norm"] <= th).astype(int)

#                 # store data required by matlab 
#                 data_mat = {
#                     "q_traj_soln": X[:, 0:N],
#                     "q_traj_fwd": solution.y[0:N, :],
#                     "obs_mat": data_scenario['obs_mat_values'].astype(dtype=np.double, order='F'),
#                     "fp_urdf": fp_urdf,  
#                 }

#                 data_soln = {
#                     "X": X,
#                     "U": U,
#                     "t_solve": t_solve,
#                     "fwd_soln": solution,
#                     "u_sq": u_sq,
#                     "u_sq_real": u_sq_real,
#                     "dif_fin_state": dif_fin_state,
#                     "curr_inf_norm": curr_inf_norm,
#                 }            

#                 if data_soln is not None:
#                     save_to_pickle(data_soln, fp_soln_store)
                
#                 if data_mat is not None:
#                     savemat(fp_mat_store, data_mat)

#                 res["fp_mat_store"] = fp_mat_store
#                 res["fp_soln_store"] = fp_soln_store
#                 res["fp_res_store"] = fp_res_store

#                 save_to_pickle(res, fp_res_store)

#                 results.append(res)
    
#     return task_done

def create_callback_store_opt_result(fp_folder_storage, idx, scenario_name, k_p_vec, k_v_vec, weight_x, weight_u, weight_xf,
                                     dt_alig, folder_scenarios, robot_name, tol, mu_init, max_iters):
    
    """
    Similar to `create_callback_mp` only that here we only solve with aligator, thus, no forward simulation is done.
    """
    def task_done(future):
        for k_p, k_v in product(k_p_vec, k_v_vec):
            fn_base = get_fn_base(idx, scenario_name, k_p, k_v, weight_x, weight_u, weight_xf,
                                  dt_alig, robot_name, tol, mu_init, max_iters)
            fp_soln = "aligator_res_" + fn_base + "data_soln.pkl"
            fp_soln_store = os.path.join(fp_folder_storage, fp_soln)
            fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
            data_scenario = loadmat(fp_mat)


            #### Literal copy of croco_wrapper.kinova_obstacles #########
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
            #### Literal copy of croco_wrapper.kinova_obstacles #########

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
                print("scenario_idx: ", scenario_name)
                print("weight_x: ", weight_x)
                print("weight_u: ", weight_u)
                print("weight_xf: ", weight_xf)
                print("dt: ", dt_alig)
                X = None
                t_solve = TIMEOUT_UNHANDLED_EXCEPTION
            
            if X is None:
                # Add the other parameters that are only in aligator:
                # mu_init, max_iters, tol, maybe another one?
                data_soln = {
                    "success": 0,
                    "idx": idx,
                    "k_p": k_p,
                    "k_v": k_v,
                    "scenario_name": scenario_name,
                    "weight_x": weight_x,
                    "weight_u": weight_u,
                    "weight_xf": weight_xf,
                    "dt_alig": dt_alig,
                    "t_solve": t_solve,
                    "n_obstacles": n_obstacles,
                    "obstacles": obstacles,
                    "tol": tol,
                    "mu_init": mu_init,
                    "max_iters": max_iters,
                    "fn_base": fn_base,
                }
            else:
                # Means we didn't timeout and aligator solved successfully
                u_sq = np.sum(U**2) * dt_alig
                data_soln = {
                    "success": 1,
                    "X": X,
                    "X0": X0,
                    "Xf": Xf,
                    "U": U,
                    "t_solve": t_solve,
                    "k_p": k_p,
                    "k_v": k_v,
                    "u_sq_soln": u_sq,
                    "dt_alig": dt_alig,
                    "idx": idx,
                    "scenario_name": scenario_name,
                    "weight_x": weight_x,
                    "weight_u": weight_u,
                    "weight_xf": weight_xf,
                    "tol": tol,
                    "mu_init": mu_init,
                    "max_iters": max_iters,         
                    "fp_soln_store": fp_soln_store,
                    "n_obstacles": n_obstacles,
                    "fn_base": fn_base,
                    "obstacles": obstacles,                    
                }
            save_to_pickle(data_soln, fp_soln_store)
    return task_done