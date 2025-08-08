import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.parameter_set import ParameterSetActivatedInputALM
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.plotting import plot_along_s_span_from_vecs
from ps_aghf.constants import ResultType
# OMNISSIAH'S BLESSINGS UPON THIS LITANY
# Parameter for ParameterSetBase
p = 7 # Number of Chebyshev nodes
k = 1e5# Penalty parameter
s_max = 0.1 # Maximum value of s

# ode solver settings
abs_tol = 1e-10
rel_tol = 1e-10
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "double-pendulum-swingup-ALM" # Name of the run

dt = 1e-4 # time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "..")

# Set up number of bodies and initial and final states
N = 2 # Number of links (joint angles dimension)
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.join(base_dir, f"urdfs/pendulums/pen-{int(N)}.urdf")
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi/2
Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi/2

# Parameters for Experiment
timeout = 60
print_debug = False
folder_store = "temp_store"
fp_folder_store = os.path.join(base_dir, "examples/", folder_store)

# create folder if it does not exist, clear contents if it does
cleanup_folder(fp_folder_store)


u_lower = np.array([[-20], [-15]], dtype=np.double, order='F')  # Lower bounds
u_upper = np.array([[20], [15]], dtype=np.double, order='F') 
k_cons = 1e1
c_cons = 1e3

#Add this test to your script:
# print("\n Testing regular AGHF for comparison...")

# pset_regular = ParameterSetBase(
#     p=7, N=N, X0=X0, Xf=Xf, name=run_name + "_regular", s_max=s_max, k=k,
#     abs_tol=abs_tol, rel_tol=rel_tol, method_name="cvode",
#     max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf
# )

# experiment_regular = Experiment([pset_regular], timeout, print_debug, folder_store)
# result_regular = experiment_regular.run_single(pset_regular, mode="general", use_jacobian=False)
# print(f"Regular AGHF result: {result_regular.type_result}, Time: {result_regular.t_solve:.2f}s")

pset = ParameterSetActivatedInputALM(
    p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k,
    abs_tol=abs_tol, rel_tol=rel_tol, method_name="cvode",
    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf,
    c_cons=c_cons, k_cons=k_cons, u_lower=u_lower, u_upper=u_upper
)
parameter_sets_ph2 = [pset] 
# solve the AGHF
experiment = Experiment(
    parameter_sets_ph2=parameter_sets_ph2,
    timeout=timeout,
    print_debug=print_debug, 
    folder_store=folder_store
    # parameter_sets_ph1=None (optional, defaults to None)
)
result = experiment.run_ALM(pset, mode="ALM", use_jacobian=False)
print(f"Finished solving in: {result.t_solve} seconds.")
if result.type_result == ResultType.SUCCESS:
    final_ps_values = result.sol[-1]  # Last time step
    print(f"Final ps_values shape: {final_ps_values.shape}")
    #print(f"Final ps_values:\n{final_ps_values}")
    
    # Split into states and multipliers
    dims = pset.get_dimensions()
    n_states_flat = (pset.p - 1) * dims['n_states']
    
    final_states = final_ps_values[:n_states_flat]
    final_states_mx = final_states.reshape(6,4)
    print(f"Final States: \n{final_states_mx}")
    final_multipliers = final_ps_values[n_states_flat:]
    #print(f"Final multipliers:\n{final_multipliers}")
    final_multipliers_matrix = final_multipliers.reshape(6, 4)
    print(f"Final multipliers reshaped:\n{final_multipliers_matrix}")
    print(f"Final states shape: {final_states.shape}")
    print(f"Final multipliers shape: {final_multipliers.shape}")
    print(f"Final multiplier range: [{np.min(final_multipliers):.3e}, {np.max(final_multipliers):.3e}]")
# Do post processing of AGHF solution to see evolution of things along s
# post_aghf = PostAghf(result)

# # Get the pseudospectral node values of the initial guess and final solution of the AGHF
# ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
# ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
# t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

# q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t_interp)
# q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t_interp)
# u_ini, _ = post_aghf.compute_u_sq(q_ini, qd_ini, qdd_ini, dt)
# u_fin, _ = post_aghf.compute_u_sq(q_fin, qd_fin, qdd_fin, dt)
# print("norm u^2 of the AGHF solution: ", u_fin)


# sol = post_aghf.first_result.sol

# # Compute how the action functional, norm u^2 and other values evolved as the AGHF solves 
# action_functional_vec, vel_dif_vec, accel_dif_vec, \
#     norm_dps_values_ds_vec, u_sq_vec, real_s_span, _, _, _, _ = \
#     post_aghf.compute_along_s(dt, sol)
    
# # Plot the evolution of the action functional,
# # the dynamics errors (vel_dif = (xdp1-xp2), accel_dif = (xddp1 - xdp2)), 
# # the norm of the ps_values (which is a proxy for dx/ds) and norm u^2
# plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, 
#                                 accel_dif_vec, norm_dps_values_ds_vec, 
#                                 u_sq_vec, real_s_span)

# Compute how the action functional, norm u^2 and other values evolved as the AGHF solves 
# action_functional_vec, barrier_vec, action_functional_with_barrier_vec, vel_dif_vec, accel_dif_vec, \
# norm_dps_values_ds_vec, u_sq_vec, real_s_span, _, _, _, _ = \
# post_aghf.compute_along_s(dt, sol)
    
# # Plot the evolution of the action functional,
# # the dynamics errors (vel_dif = (xdp1-xp2), accel_dif = (xddp1 - xdp2)), 
# # the norm of the ps_values (which is a proxy for dx/ds) and norm u^
# # ipdb.set_trace()
# plot_along_s_span_from_vecs(action_functional_vec, barrier_vec+1, action_functional_with_barrier_vec, real_s_span)

# plt.show()