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




# # Parameter for ParameterSetBase
# p = 9  # Number of Chebyshev nodes
# k = 1e4  # Penalty parameter
# s_max = 10  # Maximum value of s

# # ode solver settings
# abs_tol = 1e-4
# rel_tol = 1e-4
# method_name = "cvode"
# max_steps = 1e8
# ns_points = int(1e2)
# run_name = "kinova-obstacles"  # Name of the run

# dt = 1e-2  # Time step size for integrating the u^2

# # Get base directory path
# base_dir = os.path.join(os.path.dirname(__file__), "..")

# # Set up number of bodies and urdf file
# N = 7  # Number of links (joint angles dimension)
# j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
# fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/kinova-gen3/kinova.urdf"))

# # Set up constraint hyper-parameters
# k_cons = 1e6
# c_cons = 100

# # Parameters for Experiment
# do_plot = False # choose whether to plot the results 
# timeout = 200 
# print_debug = False

# # Setup scenarios to load obstacle data and initial and final positions from
# FOLDER_SCENARIOS = os.path.abspath( os.path.join( base_dir, "scenarios/kinova_obstacles" ) )
# SCENARIO_NAME = f"kinova_example_obstacles"
# FP_SCENARIO_IDX = os.path.join(FOLDER_SCENARIOS, f"{SCENARIO_NAME}.mat")

# # Load the scenario data and obstacle data
# data_scenario = loadmat(FP_SCENARIO_IDX)
# obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T
# # obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double).T

# # sphere = np.array([-0.2974, -0.1361, 0.5690, 0.09]).reshape(1, -1)
# sphere = np.array([-0.3432, -0.0619, 0.5208, 0.09]).reshape(1, -1)
# obs_mat[3, :] = sphere


# # define state limit constraints
# joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
# joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])

# velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
# velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

# x_lower_state = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
# x_upper_state = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
# # define input constraints
# torque_limit_lower = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
# torque_limit_upper = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')


# # Setup the initial and final states
# q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
# q_start = q_traj[0, :].reshape(N, 1)
# q_end = q_traj[-1, :].reshape(N, 1)
# qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
# qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
# X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
# Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

# print("Parameters: ")
# print("p: ", p)
# print("s_max: ", s_max)
# print("k: ", k)
# print("c_cons: ", c_cons)
# print("k_cons: ", k_cons)

# pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
#                                     max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([1, 1, 1, 0, 0, 0]),
#                                     c_cons_obs=c_cons, k_cons_obs=k_cons, obs_mat=obs_mat, scenario_name=SCENARIO_NAME, 
#                                     c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
#                                     c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, q_traj=q_traj)
# pset.obs_mat = pset.obs_mat.T.reshape(5,4)

# result = Experiment.run_single_static_phase1_phase2(pset=pset, timeout=timeout, use_jacobian=False, print_debug=False)

# print(f"Finished solving in: {result.t_solve} seconds.")

# # Do post processing of AGHF solution to see evolution of things along s
# sol = result.sol
# post_aghf = PostAghf(result)

# # Obtain the final solution
# ps_values = sol[-1, :]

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

all_res = []
# for index in range(1,20):
for index in [4]:

    SCENARIO_NAME = f'scene_{str(index).zfill(3)}'
    res_dict = {}
    res_dict["scenario_name"] = SCENARIO_NAME

    fp_scene = f'{FOLDER_SCENARIOS}/{SCENARIO_NAME}.csv' # Zero-pad scenario_idx to 3 digits
    boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)
    # obs_mat_values_spheres = boxes.get_sphere_over_approximation().astype(dtype=np.double, order='F')
    fp_data_mat = os.path.join(os.path.dirname(__file__), "mat_files/")
    data_mat = loadmat(fp_data_mat) # this data mat should be generated from matlab
    q = data_mat["q"]
    qd = data_mat["qd"]
    qdd = data_mat["qdd"]
    U_sol = data_mat["u"]

    t_interp = np.linspace(-1, 1, int((2 / dt) + 1)) # might need to avoid this +1

    X_t = np.concatenate((q, qd), axis=1)

    # # Compute u_sq of the aghf solution
    # X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp) # this is just concatenating q and qd NEED TO CHECK THIS

    # Forward simulate the AGHF solution
    k_pos = 100
    k_vel = 100
    method_name_int = 'BDF'  # RK45

    model = pin.buildModelFromUrdf(fp_urdf)

    lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                            X_t, t_interp, k_pos, k_vel)
    X0 = post_aghf.X0 # the first colum of [q, qd]
    X0 = X_t[0]
    t_simul = [t_interp[0], t_interp[-1]]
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
    
    all_res = all_res + [res_dict]

print(f"num of results genereated: {len(all_res)}")
fp_table_output = os.path.join(os.path.dirname(__file__), "result/")
df_res = create_df(all_res)
df_res.to_csv(fp_table_output)

# # Calculate number of rows needed
# num_cols = 4
# num_rows = math.ceil(post_aghf.N / num_cols)

# if do_plot:
#     # Plot all trajectories (q)
#     fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
#     axs = axs.flatten()  # Flatten the array of axes for easy iteration
#     for ii in range(post_aghf.N):
#         ax = axs[ii]
#         ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
#         ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
#         ax.legend()
#     # Remove empty subplots
#     for ax in axs[post_aghf.N:]:
#         fig.delaxes(ax)
#     plt.tight_layout()

#     # Plot all velocities (qd)
#     fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
#     axs = axs.flatten()  # Flatten the array of axes for easy iteration
#     for ii in range(post_aghf.N):
#         ax = axs[ii]
#         idx = ii + post_aghf.N  # Adjusted index for the second set of trajectories
#         ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
#         ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
#         ax.legend()
#     # Remove empty subplots
#     for ax in axs[post_aghf.N:]:
#         fig.delaxes(ax)
#     plt.tight_layout()

#     # Plot u at each joint
#     fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
#     axs = axs.flatten()
#     for ii in range(post_aghf.N):
#         ax = axs[ii]
#         ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
#         ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
#         ax.legend()
#     for ax in axs[post_aghf.N:]:
#         fig.delaxes(ax)
#     plt.tight_layout()

# norm_u_real = np.sum(U_actual * U_actual, axis=1)
# u_sq_real = dt * np.sum(norm_u_real)
# print("u^2 real when using a controller: ", u_sq_real)

# # Obtain the inf norm
# x_right_sol = solution.y[:, -1].reshape(-1, 1)
# dif_bc = Xf - x_right_sol
# dif_pos = Xf[:N, 0] - x_right_sol[:N, 0]
# dif_vel = Xf[N:, 0] - x_right_sol[N:, 0]

# # Get the norms of the dynamics violation
# inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
# inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
# inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

# print("Inf norm all: ", inf_norm_all)
# print("Inf norm pos: ", inf_norm_pos)
# print("Inf norm vel: ", inf_norm_vel)

# # Store in a mat file so we can check obstacle collision
# data_mat = {
#     "q_traj": solution.y[0:N, :],
#     "solution_y": solution.y,
#     "solution_t": solution.t,
#     "U_sol": U_sol,
#     "U_actual": U_actual,
# }

# fp_mat = os.path.join(os.getcwd(), "test_scripts/kinova/temp_storage/kinova_test_hard.mat")
# savemat(fp_mat, data_mat)

# plt.savefig("kinova_forward_simu.png")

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
