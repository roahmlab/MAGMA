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
from ps_aghf.plotting import plot_along_s_span_from_vecs

import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf

import math

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy.io import savemat, loadmat




# Parameter for ParameterSetBase
p = 9  # Number of Chebyshev nodes
k = 1e4  # Penalty parameter
s_max = 10  # Maximum value of s

# ode solver settings
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "kinova-obstacles"  # Name of the run

dt = 1e-2  # Time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "..")

# Set up number of bodies and urdf file
N = 7  # Number of links (joint angles dimension)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/kinova-gen3/kinova.urdf"))

# Set up constraint hyper-parameters
k_cons = 1e6
c_cons = 100

# Parameters for Experiment
do_plot = True # choose whether to plot the results 
timeout = 200 
print_debug = False

# Setup scenarios to load obstacle data and initial and final positions from
FOLDER_SCENARIOS = os.path.abspath( os.path.join( base_dir, "scenarios/kinova_obstacles" ) )
SCENARIO_NAME = f"kinova_example_obstacles"
FP_SCENARIO_IDX = os.path.join(FOLDER_SCENARIOS, f"{SCENARIO_NAME}.mat")

# Load the scenario data and obstacle data
data_scenario = loadmat(FP_SCENARIO_IDX)
obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T
# obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double).T

# sphere = np.array([-0.2974, -0.1361, 0.5690, 0.09]).reshape(1, -1)
sphere = np.array([-0.3432, -0.0619, 0.5208, 0.09]).reshape(1, -1)
obs_mat[3, :] = sphere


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


# Setup the initial and final states
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)
print("c_cons: ", c_cons)
print("k_cons: ", k_cons)

pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([1, 1, 1, 0, 0, 0, 0, 0]), scenario_name=SCENARIO_NAME, 
                                    c_cons_obs=c_cons, k_cons_obs=k_cons, obs_mat=obs_mat, 
                                    c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
                                    c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, 
                                    q_traj=q_traj)

experiment = Experiment([pset,], timeout, False, "")
result = experiment.run_single(pset=pset, mode="general", use_jacobian=True, skip_ph1=False, force_ph2=True)

print(f"Finished solving in: {result.t_solve} seconds.")

# # Do post processing of AGHF solution to see evolution of things along s
# sol = result.sol
# post_aghf = PostAghf(result)

# #### checking the initial traj
# ps_values_ini = pset.init_ps_values
# ps_values_post_p1 = sol[0, :]
# ps_values_fin = sol[-1, :]
# t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )


# #breakpoint()

# X_cheb_ini = pset.encode(ps_values_ini)
# Xd_cheb_ini = np.dot(pset.D, X_cheb_ini).astype(dtype=np.double, order='F')
# X_cheb_post_p1 = pset.encode(ps_values_post_p1)
# Xd_cheb_post_p1 = np.dot(pset.D, X_cheb_post_p1).astype(dtype=np.double, order='F')
# X_cheb_fin = pset.encode(ps_values_fin)
# Xd_cheb_fin = np.dot(pset.D, X_cheb_fin).astype(dtype=np.double, order='F')

# # Compute u_sq of the aghf solution
# q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t_interp)
# q_post_p1, qd_post_p1, qdd_post_p1 = post_aghf.get_q_qd_qdd(ps_values_post_p1, t_interp)
# q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t_interp)

# aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type, pset.D, pset.D2, use_jacobian=False)
# aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons_obs, pset.k_cons_obs)
# aghf_wrapper.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
# aghf_wrapper.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)


# x_ini = np.array(np.concatenate((q_ini, qd_ini), axis=1), order='F')
# xd_ini = np.array(np.concatenate((qd_ini, qdd_ini), axis=1), order='F')

# x_post_p1 = np.array(np.concatenate((q_post_p1, qd_post_p1), axis=1), order='F')
# xd_post_p1 = np.array(np.concatenate((qd_post_p1, qdd_post_p1), axis=1), order='F')

# x_fin = np.array(np.concatenate((q_fin, qd_fin), axis=1), order='F')
# xd_fin = np.array(np.concatenate((qd_fin, qdd_fin), axis=1), order='F')


# print("\n***checking initial guess:")
# flag = aghf_wrapper.constraints_checker(X_cheb_ini, Xd_cheb_ini)
# if not flag:
#     print("initial guess violate the obstacles!")
# else:
#     print("initial guess is obstacle free!")

# print("\n***checking post phase1:")
# flag = aghf_wrapper.constraints_checker(X_cheb_post_p1, Xd_cheb_post_p1)
# if not flag:
#     print("post phase1 violate the obstacles!")
# else:
#     print("post phase1 is obstacle free!")

# print("\n***checking final trajectory:")
# flag = aghf_wrapper.constraints_checker(X_cheb_fin, Xd_cheb_fin)
# if not flag:
#     print("final trajectory violate the obstacles!")
# else:
#     print("final trajectory is obstacle free!")


# save_file = False


# # data_mat = {
# #     "q_traj": x_ini.T[0:N, :],
# #     "obs_mat_values": obs_mat.T
# # }
# # fp_mat = os.path.join(os.getcwd(), "multi_cons_obs.mat")

# # if save_file:
# #     savemat(fp_mat, data_mat)

# # data_mat = {
# #     "q_traj": x_post_p1.T[0:N, :],
# #     "obs_mat_values": obs_mat.T
# # }
# # fp_mat = os.path.join(os.getcwd(), "multi_cons_obs.mat")
# # if save_file:
# #     savemat(fp_mat, data_mat)

# data_mat = {
#     "q_traj": x_fin.T[0:N, :],
#     "obs_mat_values": obs_mat.T
# }
# fp_mat = os.path.join(os.getcwd(), "multi_cons_obs_state_input.mat")
# if save_file:
#     savemat(fp_mat, data_mat)



# # g_value_for_sphere_obs = aghf_wrapper.get_g_value_for_sphere_obs()

# # # breakpoint()

# # curr_node = g_value_for_sphere_obs[0]

# # for i in range(8):
# #     for j in range(5):
# #         print(f"{curr_node[i][j]}\t", end="")
# #     print()

# # breakpoint()


# # breakpoint()
# # print("\ncomputed g_value_for_sphere_obs matrix:\n")
# # for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
# #     print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")

# # if (flag):
# #     print("\nAll clear, no node is violating the obstacles.\n")
# # else:
# #     print("\ncheck finished.\n")




