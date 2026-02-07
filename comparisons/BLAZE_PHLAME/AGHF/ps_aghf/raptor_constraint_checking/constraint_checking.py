# run aghf digit with a single obstacle

from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import interpolate_matrix
from scipy.integrate import solve_ivp
from ps_aghf.aghf import PostAghf
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.boxes import Boxes
import pinocchio as pin

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

import math
import pandas as pd
from typing import List, Dict, Any
import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy.io import savemat, loadmat



def get_obstacle_violation_info(g_values_obs):
    max_g_obs = 0
    sum_g_obs_vio = 0
    num_g_obs_vio = 0

    for i, node in enumerate(g_values_obs):
        node = node[1:, :]
        node[node < 0] = 0
        curr_max = np.max(node)
        sum_g_obs_vio += np.sum(node)
        num_g_obs_vio += np.count_nonzero(node)
        if curr_max > max_g_obs:
            max_g_obs = curr_max
    
    max_g_obs
    num_g_obs_vio

    if num_g_obs_vio == 0:
        average_obs_vio = 0
    else:
        average_obs_vio = sum_g_obs_vio / num_g_obs_vio

    return max_g_obs, num_g_obs_vio, average_obs_vio

def create_df(list_res_dict: List[Dict[str, List[Any]]]) -> pd.DataFrame:
    df = pd.DataFrame()
    
    for d in list_res_dict:
        temp_df = pd.DataFrame(d)
        df = pd.concat([df, temp_df], ignore_index=True)
    
    return df

def load_and_compute_stats(file_path):
    """Loads numeric values from a txt file and returns mean and standard deviation."""
    with open(file_path, 'r') as file:
        numbers = np.array([float(line.strip()) for line in file])
    
    return numbers.mean(), numbers.std()

def compute_U_sq(u_actual, dt):
    if len(u_actual.shape) == 1:
        u_sq = np.sum(u_actual * u_actual, axis=0) * dt
    else:
        norm_u_real = np.sum(u_actual * u_actual, axis=1)
        # riemman sum to integrate
        u_sq = dt * np.sum(norm_u_real)
    return u_sq

BUFFER_RADIUS = 0.05
base_dir = os.path.join(os.path.dirname(__file__), "../../")
FOLDER_SCENARIOS = os.path.join( base_dir, "AGHF_comparisons/sparrows_scenarios/")
N = 7
dt = 1e-2
k = 1e4 # this is dummy, just for initializing the constraint_checker
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath(os.path.join(base_dir, "ps_aghf/urdfs/kinova-gen3/kinova.urdf"))

joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])

velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

x_max_lower = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_max_upper = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
# define input constraints
u_max_lower = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
u_max_upper = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')

joint_spheres = [BUFFER_RADIUS] * 7
# indices = [2, 3, 4, 5, 16, 17, 18, 19, 20, 21]
indices = [2, 4, 16, 17, 18, 19, 20, 21]
FP_BASE_MAT_FILES = "/home/cesarramos/Downloads/kinova_raptor/Kinova_obs_experiment2"

all_res = []
# for index in range(1,20):
for index in indices:
    SCENARIO_NAME = f'scene_{str(index).zfill(3)}'
    res_dict = {}
    res_dict["scenario_name"] = SCENARIO_NAME

    fp_scene = f'{FOLDER_SCENARIOS}/{SCENARIO_NAME}.csv' # Zero-pad scenario_idx to 3 digits
    boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)
    # obs_mat_values_spheres = boxes.get_sphere_over_approximation().astype(dtype=np.double, order='F')
    
    # fp_data_mat = os.path.join(os.path.dirname(__file__), "mat_files/")
    fp_data_mat = os.path.join(FP_BASE_MAT_FILES, f"finer_trajectory-AGHF-Kinova_{SCENARIO_NAME}_trial=1.mat")
    
    
    data_mat = loadmat(fp_data_mat) # this data mat should be generated from matlab
    q = data_mat["q"]
    qd = data_mat["qd"]
    qdd = data_mat["qdd"]
    U_sol = data_mat["u"].T

    # t_interp = np.linspace(-1, 1, int((2 / dt) + 1)) # might need to avoid this +1
    t_interp = np.linspace(0, 2, int(2/dt) )

    X_t = np.concatenate((q, qd), axis=0).T

    # # Compute u_sq of the aghf solution
    # X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp) # this is just concatenating q and qd NEED TO CHECK THIS

    # Forward simulate the AGHF solution
    k_pos = 100
    k_vel = 100
    method_name_int = 'BDF'  # RK45

    model = pin.buildModelFromUrdf(fp_urdf)

    lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, model, 
                                            X_t, t_interp, k_pos, k_vel)
    # X0 = np.concatenate((q[:, 0], qd[:, 0]))
    X0 = X_t[0, :].reshape(-1, 1)
    t_simul = [t_interp[0], t_interp[-1]]
    # ipdb.set_trace()
    solution = solve_ivp(lam_ode, t_simul, X0.squeeze(), method=method_name_int, t_eval=t_interp)

    # Get actual u
    U_actual = np.zeros(shape=(t_interp.shape[0], N))

    for ii in range(solution.y.shape[1]):
        U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                    model, X_t, t_interp, k_pos, k_vel)

    dummy = Cheb(p=12, N=N, X0=X0, Xf=X0)
    aghf_wrapper_state = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type, dummy.D, dummy.D2, use_jacobian=False)
    aghf_wrapper_input = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type, dummy.D, dummy.D2, use_jacobian=False)
    aghf_wrapper_boxes = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type, dummy.D, dummy.D2, use_jacobian=False)

    tol_pos = 0.05
    tol_vel = 0.05
    tol_input = 0.05
    # setting up state constraint checker
    x_max_lower_tol = x_max_lower[:]
    x_max_lower_tol[:N] -= tol_pos
    x_max_lower_tol[N:] -= tol_vel
    x_max_upper_tol = x_max_upper[:]
    x_max_upper_tol[:N] += tol_pos
    x_max_upper_tol[N:] += tol_vel
    aghf_wrapper_state.set_activated_state_limits(x_max_lower_tol, x_max_upper_tol, 100, 100)

    # setting up input constraint checker
    u_max_lower_tol = u_max_lower[:] - tol_input
    u_max_upper_tol = u_max_upper[:] + tol_input
    aghf_wrapper_input.set_activated_input_limits(u_max_lower_tol, u_max_upper_tol, 100, 100)

    aghf_wrapper_boxes.set_activated_box_obstacles(
        boxes.get_cpp_format("obstacle_centers"),
        boxes.get_cpp_format("obstacle_rotations"),
        boxes.get_cpp_format("obstacle_dimensions"),
        joint_spheres,
        100,
        100
    )
    # TO be implemented cons_flag[3], cons_flag[4]        


    q = solution.y[:N, :].T.astype(dtype=np.double, order='F')
    qd = solution.y[N:, :].T.astype(dtype=np.double, order='F')
    qdd_fake = (qd * 0.0).astype(dtype=np.double, order='F')
    
    # ipdb.set_trace()



    flag_state = aghf_wrapper_state.constraints_checker_beta(q, qd, 
                                                U_actual.astype(dtype=np.double, order='F'), qdd_fake)
    res_dict['post_fwd_sim_constraint_checker_state'] = int(flag_state)

    flag_input = aghf_wrapper_input.constraints_checker_beta(q, qd, 
                                                U_actual.astype(dtype=np.double, order='F'), qdd_fake)
    res_dict['post_fwd_sim_constraint_checker_input'] = int(flag_input)

    flag_boxes = aghf_wrapper_boxes.constraints_checker_beta(q, qd, 
                                                U_actual.astype(dtype=np.double, order='F'), qdd_fake)
    res_dict['post_fwd_sim_constraint_checker_boxes'] = int(flag_boxes)


    ####################################
    # box obs
    g_value_box = aghf_wrapper_boxes.get_g_value_for_box_obs()
    max_g_box, num_g_box, average_box_vio = get_obstacle_violation_info(g_value_box)
    res_dict['max_box_obs_vio'] = max_g_box
    res_dict['number_box_obs_vio'] = num_g_box
    res_dict['average_box_obs_vio'] = average_box_vio

    ##################################

    g_values_state = aghf_wrapper_state.get_g_value_for_upper_and_lower()
    x_upper = x_max_upper.reshape(-1, 1)
    x_lower = x_max_lower.reshape(-1, 1)
    denominator = np.concatenate((x_upper, abs(x_lower)), axis=1)
    max_percentage_state = 0
    sum_percentage_state = 0
    num_percentage_state = 0
    i = 0
    for i, node in enumerate(g_values_state):
        node[node < 0] = 0
        curr_max = np.max(node / denominator)
        sum_percentage_state += np.sum(node / denominator)
        num_percentage_state += np.count_nonzero(node)
        if curr_max > max_percentage_state:
            max_percentage_state = curr_max
            max_i = i

    res_dict['max_state_percentage_violation'] = max_percentage_state

    res_dict['number_state_percentage_violation'] = num_percentage_state

    if num_percentage_state == 0:
        res_dict['average_state_percentage_violation'] = 0
    else:
        res_dict['average_state_percentage_violation'] = sum_percentage_state / num_percentage_state
    
    # add mean solve time
    fn_solve_time = f"solve_times-AGHF-Kinova_{SCENARIO_NAME}.txt"
    fp_solve_time = os.path.join(FP_BASE_MAT_FILES, fn_solve_time)
    mean_solve_time, std_solve_time = load_and_compute_stats(fp_solve_time)
    res_dict['mean_solve_time'] = mean_solve_time
    res_dict['std_solve_time'] = std_solve_time
    
    # add infinity norm
    # ipdb.set_trace()
    Xf_desired = np.concatenate((boxes.q_goal, np.zeros((N))))
    Xf_int = np.concatenate((q[-1, :], qd[-1, :]))
    res_dict['inf_norm'] = np.linalg.norm(Xf_desired - Xf_int, ord=np.inf)
    
    # Compute u_sq
    res_dict['u_sq'] = compute_U_sq(U_actual, dt)
    # ipdb.set_trace()
    
    all_res = all_res + [res_dict]

# ipdb.set_trace()

print(f"num of results genereated: {len(all_res)}")
fp_table_output = os.path.join(os.path.dirname(__file__), "result/raptor_res.csv")
# df_res = create_df(all_res)
df_res = pd.DataFrame(all_res)
df_res.to_csv(fp_table_output)

# df_res[ (df_res['inf_norm'] < 0.05 ) & ( df_res['average_box_obs_vio'] == 0)]\
#     [['scenario_name', 'mean_solve_time', 'std_solve_time', 'inf_norm', 'post_fwd_sim_constraint_checker_input', 'average_state_percentage_violation']]

ipdb.set_trace()