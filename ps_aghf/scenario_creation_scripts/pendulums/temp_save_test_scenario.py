# This example shows how to use the ps_asghf to generate a trajectory 
# to move the double pendulum from some initial to final position while enforcing state constraints

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import math

from ps_aghf.cheb import Cheb
from ps_aghf.aghf import Aghf
from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.parameter_set import ParameterSetActivatedState
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.utils import interpolate_matrix
from scipy.integrate import solve_ivp
from ps_aghf.plotting import plot_along_s_span_from_vecs


# Parameter for ParameterSetBase
p = 11 # Number of Chebyshev nodes
k = 1e5 # Penalty parameter
s_max = 1 # Maximum value of s
do_plot = 1

# ode solver settings
abs_tol = 1e-10
rel_tol = 1e-10
method_name = "cvode"
max_steps = 1e5
ns_points = int(1e2)
run_name = "5link-pendulum-swingup_statecons_inputcons" # Name of the run

dt = 1e-2 # time step size for integrating the u^2

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "../..")

# Set up number of bodies and initial and final states
N = 5 # Number of links (joint angles dimension)
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')       
fp_urdf = os.path.join(base_dir, f"urdfs/pendulums/pen-{int(N)}.urdf")
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi/2
Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi/2

# Set up constraint hyper-parameters
k_cons = 1e5
c_cons = 50

# Setup state limits
x_max = np.array([50,50,50,50,50, 50,50,50,50,50], dtype=np.double, order='F')

# Setup input limits
u_max = np.array([1000, 1000, 1000, 1000, 1000], dtype=np.double, order='F')

# Setup state limits
# x_max = np.array([50,50,50,50,50,50, 10,50,50,50,50,50], dtype=np.double, order='F')

# # Setup input limits
# u_max = np.array([1000, 1000, 1000, 1000, 1000, 1000], dtype=np.double, order='F')

# indicate what type of constraints are active
# cons_flag[0] = 1 if obstacle constraints are active
# cons_flag[1] = 1 if state constraints are active
# cons_flag[2] = 1 if input constraints are active
cons_flag=np.array([0, 0, 1])

# Parameters for Experiment
timeout = 60
print_debug = False



pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                    max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=cons_flag, scenario_name=run_name, 
                                    c_cons_obs=c_cons, k_cons_obs=k_cons, c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= -x_max, x_upper_state=x_max, 
                                    c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=-u_max, u_upper_input=u_max)


# pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
#                                     max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, cons_flag=np.array([0, 0, 1]), 
#                                     c_cons_obs=c_cons, k_cons_obs=k_cons, obs_mat=obs_mat, scenario_name=SCENARIO_NAME, 
#                                     c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state= x_lower_state, x_upper_state=x_upper_state, 
#                                     c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=torque_limit_lower, u_upper_input=torque_limit_upper, q_traj=q_traj)

# pset = ParameterSetActivatedState(p, N, X0, Xf, run_name, s_max, 
#                             k, abs_tol, rel_tol, method_name, 
#                             max_steps, ns_points, j_type, fp_urdf,
#                             c_cons, k_cons, -x_max, x_max)

# # Override init_ps_values with the values used in matlab. This functionality should be moved
# # to ParameterSetBase soon.
# pset.init_ps_values = init_ps_values

# result = Experiment.run_single_static(pset, timeout, mode="general", use_jacobian=True, print_debug=False)
# print(f"Finished solving in: {result.t_solve} seconds.")

X = pset.encode(pset.init_ps_values)
Xd = np.dot(pset.D, X).astype(dtype=np.double, order='F')

result = Experiment.run_single_static_phase1_phase2(pset, timeout, mode="general", use_jacobian=False, print_debug=False)
print(f"Finished solving in: {result.t_solve} seconds.")

# Do post processing of AGHF solution to see evolution of things along s
post_aghf = PostAghf(result)

ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
ps_values_fin = post_aghf.first_result.sol[-1, :].reshape(-1, 1)
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

# get u_sq of the initial solution at the ps_nodes
q_nodes_ini, qd_nodes_ini, qdd_nodes_ini = post_aghf.get_q_qd_qdd(ps_values_ini, pset.cheb_t)
U_nodes_ini = post_aghf.compute_u_matrix(q_nodes_ini, qd_nodes_ini, qdd_nodes_ini)

# Compute u_sq of the aghf solution
# q_ini, qd_ini, qdd_ini = post_aghf.get_q_qd_qdd(ps_values_ini, t_interp)
q_fin, qd_fin, qdd_fin = post_aghf.get_q_qd_qdd(ps_values_fin, t_interp)
U_sol = post_aghf.compute_u_matrix(q_fin, qd_fin, qdd_fin)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values_fin, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q_fin, qd_fin, qdd_fin, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# import ipdb; ipdb.set_trace()

# Uncomment this block to plot the quantities along the s-span
action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
    u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, result.sol)
plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec, 
    norm_dps_values_ds_vec, u_sq_vec, real_s_span)
# import ipdb; ipdb.set_trace()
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


plt.show()

"""
We solve the AGHF for the double pendulum with state constraints activated, the barrier has the form
b_i(x) = k_cons * g_i(x)^2 * S(g_i(x)) 
where g_i(x) is an inequality constraint, and S(g_i(x)) is the step function(or activation function).
We use the parameters from matlab produced by the script "dp_state_constraints_gen_param.m"
and stored in the .mat file: "data_double_pendulum_aghf_soln_state_constraints.mat"
"""