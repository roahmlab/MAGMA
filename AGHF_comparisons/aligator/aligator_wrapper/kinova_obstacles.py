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

TIMEOUT_T_SOLVE = 99_999
TIMEOUT_UNHANDLED_EXCEPTION = 88_888

def get_x0_xf_obstacles(scenario_idx, folder_scenarios):
    fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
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
    return x0, xf, obstacles

def create_scenario_idx_to_IT(scenario_indices, folder_scenarios, dt_vec, t_total, N):
    scenario_idx_dt_to_IT = {scenario_idx: {} for scenario_idx in scenario_indices}
    for scenario_idx in scenario_indices:
        for dt in dt_vec:
            fp_mat = os.path.join(folder_scenarios, f"scenario_{scenario_idx}.mat")
            data_scenario = loadmat(fp_mat)
            x0, xf, _ = get_x0_xf_obstacles(scenario_idx, folder_scenarios)
            q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
            num_times = math.ceil(t_total / dt)
            init_xs, init_us = gen_init_guess_from_q_traj(q_traj, N, num_times, x0, xf)

            scenario_idx_dt_to_IT[scenario_idx][dt] = (init_xs, init_us)
    return scenario_idx_dt_to_IT


def create_callback_mp(fp_folder_storage, scenario_idx, k_controller, w_x, w_u, w_xf, dt, robot_name, fp_urdf, t_eval_fwd, t_total,
                       folder_scenarios, ths, tol, mu_init, max_iters, results):
    # Think of a way to store results, passing a list might work but not sure if it is thread safe.
    
    def task_done(future):
        # print("Entering callback")
        fn_base = f"kinova_constrained-sc_idx={scenario_idx}-k_cont={k_controller}-weight_x={w_x}" + \
                f"-weight_u={w_u}-weight_xf={w_xf}-dt={dt}-robot_name={robot_name}-tol={tol}"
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
            # print("shape X: ", X.shape)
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
            print("weight_x: ", w_x)
            print("weight_u: ", w_u)
            print("weight_xf: ", w_xf)
            print("dt: ", dt)
            X = None
            t_solve = TIMEOUT_UNHANDLED_EXCEPTION
            data_soln = None
            data_mat = None

        if X is None:
            res = {
                "k_controller": k_controller,
                "scenario_idx": scenario_idx,
                "weight_x": w_x,
                "weight_u": w_u,
                "weight_xf": w_xf,
                "dt": dt,
                "t_solve": t_solve,
                "tol": tol,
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
                "k_controller": k_controller,
                "scenario_idx": scenario_idx,
                "weight_x": w_x,
                "weight_u": w_u,
                "weight_xf": w_xf,
                "dt": dt,
                "u_sq_soln": u_sq,
                "t_solve": t_solve,
                "u_sq_real": u_sq_real,
                "inf_norm": curr_inf_norm,
                "tol": tol,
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

