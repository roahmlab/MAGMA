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
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.plotting import plot_along_s_span_from_vecs_beta

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.boxes import Boxes

import math

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy.io import savemat, loadmat




# Parameter for ParameterSetBase
p = 7  # Number of Chebyshev nodes
k_ph1 = 1e3  # Penalty parameter
k_ph2 = 1e5
s_max = 500.0  # Maximum value of s

# ode solver settings
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "kinova-obstacles"  # Name of the run

dt = 1e-2  # Time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "../..")

# Set up number of bodies and urdf file
N = 7  # Number of links (joint angles dimension)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath(os.path.join(base_dir, "ps_aghf/urdfs/kinova-gen3/kinova.urdf"))

BUFFER_RADIUS = 0.05

joint_spheres = [BUFFER_RADIUS] * N

# Set up constraint hyper-parameters
k_cons_obs = 1e6
c_cons_obs = 150

k_cons_state_ph1 = 1e5
c_cons_state_ph1 = 150

k_cons_state_ph2 = 1e3
c_cons_state_ph2 = 250

k_cons_input_ph1 = 1e5
c_cons_input_ph1 = 150

k_cons_input_ph2 = 1e3
c_cons_input_ph2 = 250

k_cons_box = 1e4
c_cons_box = 250

TIME_SCALING_FACTOR = 1.0

# Parameters for Experiment
do_plot = True # choose whether to plot the results 
timeout = 120 
print_debug = False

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


# define state limit constraints
joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])

velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

x_lower_state = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_upper_state = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
# define input constraints
torque_limit_lower = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
torque_limit_upper = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')


# # Setup the initial and final states
# q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
# q_start = q_traj[0, :].reshape(N, 1)
# q_end = q_traj[-1, :].reshape(N, 1)
# qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
# qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
# X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
# Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

indices = [2, 4, 16, 17, 18, 19, 20, 21]
# indices = [4, ]

color_idx = 0
for index in indices:

    scenario_name = f"scene_{str(index).zfill(3)}"

    SCENARIO_NAME = f"scene_{index}"

    folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/sparrows_scenarios")
            
    # fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
    fp_scene = os.path.join(folder_scenarios, f'{folder_scenarios}/scene_{str(index).zfill(3)}.csv') # Zero-pad scenario_idx to 3 digits
    # fp_spheres = f'{FOLDER_SCENARIOS}/sph_approx_sc_{index}.mat'

    boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)
    obs_mat_values_spheres = boxes.get_sphere_over_approximation().astype(dtype=np.double, order='F')
    # obs_mat_values_spheres = boxes.get_sphere_over_approximation().T.reshape(-1,4).astype(dtype=np.double, order='F')
    q_start = boxes.q_start.reshape(7)
    q_end = boxes.q_goal.reshape(7)
    qd_start = boxes.q_start * 0.0
    qd_end = boxes.q_start * 0.0
    X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F').reshape(-1, 1)
    Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F').reshape(-1, 1)

    # breakpoint()

    stop_criteria = {
        'value': 2.5,
        'type': "dx_ds",
    }

    # print("Parameters: ")
    # print("p: ", p)
    # print("s_max: ", s_max)
    # print("k: ", k)
    # print("c_cons: ", c_cons)
    # print("k_cons: ", k_cons)
    print("stop_criteria: ", stop_criteria)

    pset_ph1 = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k_ph1, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                        max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([1, 1, 1, 0, 0, 0, 0]), scenario_name=SCENARIO_NAME,
                                        c_cons_obs=c_cons_obs, k_cons_obs=k_cons_obs, obs_mat=obs_mat_values_spheres,  
                                        c_cons_state=c_cons_state_ph1, k_cons_state=k_cons_state_ph1, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
                                        c_cons_input=c_cons_input_ph1, k_cons_input=k_cons_input_ph1, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                                        q_traj=None, time_scaling_factor=TIME_SCALING_FACTOR, joint_spheres=joint_spheres,)

    pset_ph2 = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k_ph2, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                        max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([0, 1, 1, 0, 0, 0, 1]), scenario_name=SCENARIO_NAME, 
                                        c_cons_state=c_cons_state_ph2, k_cons_state=k_cons_state_ph2, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
                                        c_cons_input=c_cons_input_ph2, k_cons_input=k_cons_input_ph2, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                                        q_traj=None, boxes=boxes, k_cons_box=k_cons_box, c_cons_box=c_cons_box, joint_spheres=joint_spheres, time_scaling_factor=TIME_SCALING_FACTOR)

    ####################### stop criteria experiment start here #######################

    # breakpoint()

    experiment = Experiment(parameter_sets_ph2=[pset_ph2,], timeout=timeout, print_debug=False, folder_store="", parameter_sets_ph1=[pset_ph1, ], stop_criteria = stop_criteria)
    # experiment = Experiment(parameter_sets_ph2=[pset_ph2,], timeout=timeout, print_debug=False, folder_store="", parameter_sets_ph1=[pset_ph1, ])

    result = experiment.run_single(pset=pset_ph2, pset_ph1=pset_ph1, mode="general", use_jacobian=True, skip_ph1=False, force_ph2=True)

    ph2_truncate_s = result.post_ph2_stats["ph2_truncate_s"]
    ph2_truncate_AF = result.post_ph2_stats["ph2_truncate_AF"]
    curr_min_s = result.post_ph2_stats["ph2_min_s"]
    curr_min_AF = result.post_ph2_stats["ph2_min_AF"]

    ph1_truncate_s = result.post_ph1_stats["ph1_truncate_s"]
    ph1_truncate_AF = result.post_ph1_stats["ph1_truncate_AF"]
    ph1_min_s = result.post_ph1_stats["ph1_min_s"]
    ph1_min_AF = result.post_ph1_stats["ph1_min_AF"]

    # breakpoint()
    ####################### stop criteria experiment end here #######################

    # result.pset.cons_flag = [1, 1, 1, 0, 0, 0, 0]

    # result.pset.k_cons_obs = 1e6
    # result.pset.c_cons_obs = 150
    # result.pset.obs_mat=obs_mat_values_spheres
    
    # breakpoint()
    print(f"Finished solving in: {result.t_solve} seconds.")

    post_aghf = PostAghf(result)
    sol = result.sol
    sol_ph1 = result.sol_ph1


    # action_functional_with_barrier_vec_ph1, real_s_span_ph1 = post_aghf.compute_along_s_lite(dt, sol_ph1, True)

    # idx = np.searchsorted(real_s_span_ph1, ph1_min_s)
    # action_functional_with_barrier_vec_ph1 =  action_functional_with_barrier_vec_ph1[:idx]
    # real_s_span_ph1 = real_s_span_ph1[:idx]

    # breakpoint()
    action_functional_with_barrier_vec, real_s_span = post_aghf.compute_along_s_lite(dt, sol, False)

    # breakpoint()

    # af = np.concatenate((action_functional_with_barrier_vec_ph1, action_functional_with_barrier_vec))
    # real_s_span = real_s_span + real_s_span_ph1[-1]
    # rsp = np.concatenate((real_s_span_ph1, real_s_span))

    
    # breakpoint()
    # plot_along_s_span_from_vecs_beta(action_functional_with_barrier_vec_ph1, real_s_span_ph1, title=SCENARIO_NAME)
    plot_along_s_span_from_vecs_beta(action_functional_with_barrier_vec, real_s_span, green_idx=color_idx, title=SCENARIO_NAME)
    color_idx += 1
    # plot_along_s_span_from_vecs_beta(af, rsp, title=SCENARIO_NAME)



    # plot_along_s_span_from_vecs(action_functional_with_barrier_vec, action_functional_with_barrier_vec_cheb, dA_ds_vec, norm_dps_values_ds_vec, u_sq_vec, real_s_span, title=SCENARIO_NAME, 
    #                             ph2_truncate_s=ph2_truncate_s, ph2_truncate_AF=ph2_truncate_AF)

    # breakpoint()