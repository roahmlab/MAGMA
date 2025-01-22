# This example shows how to use the ps_asghf to generate a trajectory 
# to move the double pendulum from some initial to final position while enforcing state constraints

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import math
from scipy.io import loadmat
import aghf_pybind

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedState
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import interpolate_matrix
from scipy.integrate import solve_ivp
from ps_aghf.plotting import plot_along_s_span_from_vecs


# Parameter for ParameterSetBase
p = 9 # Number of Chebyshev nodes
k = 1e4 # Penalty parameter
s_max = 10 # Maximum value of s
do_plot = True

# ode solver settings
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
run_name = "kinova_obs" # Name of the run

dt = 1e-2 # time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "../../..")

# Set up number of bodies and initial and final states
N = 7  # Number of links (joint angles dimension)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath(os.path.join(base_dir, "urdfs/kinova-gen3/kinova.urdf"))

fp_data = os.path.join(base_dir, "scenarios/kinova_obstacles/test_easy_1.mat")
data = loadmat(fp_data)

obs_mat = data["obs_mat_values"].astype(dtype=np.double, order='F')
sphere = np.array([-0.3516, -0.4680, 0.1970, 0.09]).reshape(-1)
obs_mat[:, 3] = sphere
obs_mat = obs_mat.reshape(-1, 4)

joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])

velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])

# Setup state limits
x_lower_state = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_upper_state = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')

# Setup state limits
torque_limit_lower = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F')
torque_limit_upper = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')

q_traj = data["q_traj"]
qd_start = data["qd_start"]
qd_end = data["qd_end"]


X0 = np.concatenate((q_traj[0].reshape(N, 1), qd_start), axis=0).astype(dtype=np.double, order='F')
Xf = np.concatenate((q_traj[-2].reshape(N, 1), qd_end), axis=0).astype(dtype=np.double, order='F')

# Set up constraint hyper-parameters
k_cons = 1e6
c_cons = 100

# indicate what type of constraints are active
# cons_flag[0] = 1 if obstacle constraints are active
# cons_flag[1] = 1 if state constraints are active
# cons_flag[2] = 1 if input constraints are active
cons_flag=np.array([1, 1, 1, 0, 0, 0])

# Parameters for Experiment
timeout = 200
print_debug = False

pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=cons_flag, scenario_name=run_name, IC_type="straight_line_no_manifold", 
                                    obs_mat=obs_mat, c_cons_obs=c_cons, k_cons_obs=1e7, c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
                                    c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper,
                                    c_cons_input_endpoint=c_cons, k_cons_input_endpoint=k_cons, u_lower_input_endpoint=torque_limit_lower, u_upper_input_endpoint=torque_limit_upper)

# breakpoint()
# # Function for AGHF no phase1-phase2 (just phase2)
# result = Experiment.run_single_static(pset, timeout, mode="general")
# print(f"Finished solving in: {result.t_solve} seconds.")

# Function for AGHF WITH phase1-phase2
result = Experiment.run_single_static_phase1_phase2(pset, timeout, mode="general", use_jacobian=True, print_debug=False, force_ph2=True)
print(f"Finished solving in: {result.t_solve} seconds.")

# Uncomment this block to plot the quantities along the s-span


# Do post processing of AGHF solution to see evolution of things along s
post_aghf = PostAghf(result)

# sol = result.sol
# action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
#     u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)
# plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec, 
#     norm_dps_values_ds_vec, u_sq_vec, real_s_span)

ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

# Compute u_sq of the aghf solution
q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t_interp)
q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t_interp)
U_sol = post_aghf.compute_u_matrix(q_fin, qd_fin, qdd_fin)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values_fin, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q_fin, qd_fin, qdd_fin, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# Forward simulate the AGHF solution
k_pos = 100
k_vel = 100
method_name_int = 'BDF'  # RK45
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos, k_vel)
X0 = post_aghf.X0
t_simul = [t_interp[0], t_interp[-1]]
solution = solve_ivp(lam_ode, t_simul, X0.squeeze(), method=method_name_int, t_eval=t_interp)

# Get actual u
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                 post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
    
# get real u_sq
norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
print("u^2 real when using a controller: ", u_sq_real)

# use constraint checker to check final solution of the forward simulation.

aghf_wrapper = aghf_pybind.AghfPybindWrapper(fp_urdf, k, j_type, pset.D, pset.D2)
aghf_wrapper.set_activated_obstacles(pset.obs_mat, pset.c_cons_obs, pset.k_cons_obs)
aghf_wrapper.set_activated_state_limits(pset.x_lower_state, pset.x_upper_state, pset.c_cons_state, pset.k_cons_state)
aghf_wrapper.set_activated_input_limits(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)
aghf_wrapper.set_activated_input_limits_endpoint(pset.u_lower_input, pset.u_upper_input, pset.c_cons_input, pset.k_cons_input)

X_cheb_ini = pset.encode(ps_values_ini)
Xd_cheb_ini = np.dot(pset.D, X_cheb_ini).astype(dtype=np.double, order='F')
# X_cheb_post_p1 = pset.encode(ps_values_post_p1)
# Xd_cheb_post_p1 = np.dot(pset.D, X_cheb_post_p1).astype(dtype=np.double, order='F')
X_cheb_fin = pset.encode(ps_values_fin)
Xd_cheb_fin = np.dot(pset.D, X_cheb_fin).astype(dtype=np.double, order='F')


print("\n***checking post_ph1 guess:")
flag = aghf_wrapper.constraints_checker(X_cheb_ini, Xd_cheb_ini)
if not flag:
    print("initial guess violate the constraints!")
else:
    print("initial guess satisfy all the constraints!")
    
print("\n***checking final guess:")
flag = aghf_wrapper.constraints_checker(X_cheb_fin, Xd_cheb_fin)
if not flag:
    print("final trajectory violate the constraints!")
else:
    print("final trajectory satisfy all the constraints!")

# Calculate number of rows needed
num_cols = 4
num_rows = math.ceil(post_aghf.N / num_cols)

############## PLOTTING ################
if do_plot:
    # Plot all trajectories (q)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(t_interp, q_fin[:, ii], label=f'Integrated Trajectory, q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

    # Plot all velocities (qd)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        idx = ii + post_aghf.N
        ax = axs[ii]
        ax.plot(t_interp, qd_fin[:, ii], label=f'Integrated Trajectory qd_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig("test_easy_1_traj.png")

    # Plot u at each joint
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(t_interp, U_actual[:, ii], label=f'u{ii}: Actual/real')
        ax.plot(t_interp, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
        ax.legend()
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()


plt.savefig("test_easy_1.png")

"""
We solve the AGHF for the double pendulum with state constraints activated, the barrier has the form
b_i(x) = k_cons * g_i(x)^2 * S(g_i(x)) 
where g_i(x) is an inequality constraint, and S(g_i(x)) is the step function(or activation function).
We use the parameters from matlab produced by the script "dp_state_constraints_gen_param.m"
and stored in the .mat file: "data_double_pendulum_aghf_soln_state_constraints.mat"
"""