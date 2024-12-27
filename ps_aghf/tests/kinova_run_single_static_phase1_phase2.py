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
k = 1e6  # Penalty parameter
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
c_cons = 50

# Parameters for Experiment
do_plot = True # choose whether to plot the results 
timeout = 200 
print_debug = False

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)
print("c_cons: ", c_cons)
print("k_cons: ", k_cons)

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

# Setup the initial and final states
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

# print("obs_mat: ", obs_mat)

pset = ParameterSetActivatedSimpleSphere(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                         max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, c_cons=c_cons, k_cons=k_cons, obs_mat=obs_mat,
                                         scenario_name=SCENARIO_NAME, q_traj=q_traj)
pset.obs_mat = pset.obs_mat.T.reshape(5,4)
pset.c_cons = 100

pset.k = 10000 ### k is updated here, we have to set k smaller than k_cons so that in phase2 the trajectory would remain inside feasible domain

print(f"k = {pset.k}")

result = Experiment.run_single_static_phase1_phase2(pset=pset, timeout=timeout, use_jacobian=False, print_debug=False)


print(f"Finished solving in: {result.t_solve} seconds.")

# Do post processing of AGHF solution to see evolution of things along s
sol = result.sol
post_aghf = PostAghf(result)

#### checking the initial traj
ps_values_ini = pset.init_ps_values
ps_values_post_phase1 = sol[0, :]
ps_values_fin = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )


#breakpoint()

X_cheb_post_phase1 = pset.encode(ps_values_post_phase1)
X_cheb_fin = pset.encode(ps_values_fin)

# Compute u_sq of the aghf solution
q_ini_i, qd_ini_i, qdd_ini_i = post_aghf.get_q_qd_qdd(ps_values_ini, t_interp)
q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_post_phase1, t_interp)
q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t_interp)

aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type)

#pset.obs_mat = pset.obs_mat.T.reshape(5,4)
aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons, pset.k_cons)


x_ini_i = np.array(np.concatenate((q_ini_i, qd_ini_i), axis=1), order='F')

x_ini = np.array(np.concatenate((q_ini, qd_ini), axis=1), order='F')
xd_ini = np.array(np.concatenate((qd_ini, qdd_ini), axis=1), order='F')
x_fin = np.array(np.concatenate((q_fin, qd_fin), axis=1), order='F')
xd_fin = np.array(np.concatenate((qd_fin, qdd_fin), axis=1), order='F')
#breakpoint()
print("\n**checking initial guess:\n")
# x_ini = np.array(x_ini[0, :].reshape(1, -1), order='F')
# xd_ini = np.array(xd_ini[0, :].reshape(1, -1), order='F')


flag = aghf_wrapper.constraints_checker(X_cheb_post_phase1, X_cheb_post_phase1)

if not flag:
    print("post phase1 violate the obstacles!")
else:
    print("post phase1 is obstacle free!")

flag = aghf_wrapper.constraints_checker(X_cheb_fin, X_cheb_fin)

if not flag:
    print("final trajectory violate the obstacles!")
else:
    print("final trajectory is obstacle free!")

data_mat = {
    "q_traj": x_ini_i.T[0:N, :],
    "obs_mat_values": obs_mat.T
}

# breakpoint()

fp_mat = os.path.join(os.getcwd(), "obs_kinova_phase1phase2_ini_cons_100.mat")
savemat(fp_mat, data_mat)

data_mat = {
    "q_traj": x_ini.T[0:N, :],
    "obs_mat_values": obs_mat.T
}

# breakpoint()

fp_mat = os.path.join(os.getcwd(), "obs_kinova_phase1phase2_post_phase1_cons_100.mat")
savemat(fp_mat, data_mat)

data_mat = {
    "q_traj": x_fin.T[0:N, :],
    "obs_mat_values": obs_mat.T
}

# breakpoint()

fp_mat = os.path.join(os.getcwd(), "obs_kinova_phase1phase2_post_phase2_cons_100.mat")
savemat(fp_mat, data_mat)



# g_value_for_sphere_obs = aghf_wrapper.get_g_value_for_sphere_obs()

# # breakpoint()

# curr_node = g_value_for_sphere_obs[0]

# for i in range(8):
#     for j in range(5):
#         print(f"{curr_node[i][j]}\t", end="")
#     print()

# breakpoint()


# breakpoint()
# print("\ncomputed g_value_for_sphere_obs matrix:\n")
# for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
#     print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")

# if (flag):
#     print("\nAll clear, no node is violating the obstacles.\n")
# else:
#     print("\ncheck finished.\n")




#######uncomment here to check final trajectory
# print("\n**checking finial traj:\n")
# flag = aghf_wrapper.constraints_checker(x_fin, xd_fin)

# g_value_for_sphere_obs = aghf_wrapper.get_g_value_for_sphere_obs()
# print(g_value_for_sphere_obs[0][3][2])
# # print("\ncomputed g_value_for_sphere_obs matrix:\n")
# # for node in g_value_for_sphere_obs: # because there is only one obstacle in the test case, the each 'node' matrix would only have 1 dimension
# #     print(f"{node[0][0]}    {node[1][0]}    {node[2][0]}")

# # if (flag):
# #     print("\nAll clear, no node is violating the obstacles.\n")
# # else:
# #     print("\ncheck finished.\n")


# #breakpoint()

# # # Store in a mat file so we can check obstacle collision
# data_mat = {
#     "q_traj": x_ini.T[0:N, :],
#     "obs_mat_values": obs_mat.T
# }

# breakpoint()

# fp_mat = os.path.join(os.getcwd(), "test_constraint_checker_kinova_initial_traj.mat")
# savemat(fp_mat, data_mat)