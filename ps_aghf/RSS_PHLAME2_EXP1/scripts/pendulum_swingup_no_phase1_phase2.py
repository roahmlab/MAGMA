import numpy as np
import os
import math
from scipy.io import loadmat, savemat
import matplotlib.pyplot as plt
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
import aghf_pybind
import ipdb


p = 7
k = 1e6
s_max = 1
do_plot = True
abs_tol = 1e-10
rel_tol = 1e-10
method_name = "cvode"
max_steps = 1e5
ns_points = int(1e2)
dt = 1e-2
timeout = 60
print_debug = False
k_cons = 1e3
c_cons = 50

# folders
base_dir = os.path.join(os.path.dirname(__file__), "../../../")
fp_folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios")
fp_urdfs = os.path.join(base_dir, "ps_aghf/urdfs/pendulums")
fp_storage = os.path.join(os.path.dirname(__file__), "../storage")
fp_plots = os.path.join(os.path.dirname(__file__), "../plots")

# number of links being tested - START LOOPING HERE
N = 2

j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
scenario_name = f"scenario_pendulum_swingup_n_links={int(N)}"
scenario_file = os.path.join(fp_folder_scenarios, f"{scenario_name}.mat")
urdf_file = os.path.join(fp_urdfs, f"pen-{int(N)}.urdf")
data_scenario = loadmat(scenario_file)
run_name = f"{int(N)}link-pendulum-swingup-statecons-inputcons"
# get X
q_traj = data_scenario["q_traj"].astype(dtype=np.double, order='F')
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario["qd_start"].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario["qd_end"].astype(dtype=np.double, order='F').reshape(N, 1)
X0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F')
Xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F')
# state limits
x_max = data_scenario["x_max"].astype(dtype=np.double, order='F').reshape(2 * N, 1)
print("x_max:")
print(x_max)
# input limits
# u_max = np.array([1000, 1000, 1000]).reshape(-1, 1).astype(dtype=np.double, order='F')
u_max = data_scenario["u_max"].astype(dtype=np.double, order='F').reshape(N, 1)
print("u_max:")
print(u_max)

# constraints
cons_flag = np.array([0, 1, 1, 0, 0, 0])
# parameter set
pset = ParameterSetActivated(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                             max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=urdf_file, cons_flag=cons_flag, scenario_name=run_name, 
                             c_cons_state=c_cons, k_cons_state=k_cons, x_lower_state=-x_max, x_upper_state=x_max, 
                             c_cons_input=c_cons, k_cons_input=k_cons, u_lower_input=-u_max, u_upper_input=u_max,
                             c_cons_input_endpoint=c_cons, k_cons_input_endpoint=k_cons, u_lower_input_endpoint=-u_max, u_upper_input_endpoint=u_max,
                             IC_type="low_acc_constrained", min_acc_val=9)

experiment = Experiment(pset, 100, print_debug=print_debug, folder_store="temp")
# elf, pset, mode="general", use_jacobian=True, skip_ph1=False
result = experiment.run_single(pset, mode="general", use_jacobian=True, skip_ph1=True)

# result = Experiment.run_single_static(pset, timeout, mode="general", use_jacobian=True, print_debug=print_debug)

solve_time = result.t_solve
print(f"solve time: {solve_time}")
ps_values = result.sol[-1, :]

fp = os.path.join(fp_storage, f"pendulum_swingup_N={int(N)}_results.mat")

data = {
    "initial_guess": q_traj,
    "solution": ps_values,
    "solve_time": solve_time,
    "x_max": x_max,
    "u_max": u_max,
    "k": k,
    "p": p,
    "N": N
}

savemat(fp, data)    

print(f"Finished solving in: {result.t_solve} seconds.")

sol = result.sol
post_aghf = PostAghf(result)
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )
chebnodes = pset.cheb_t

# analyze initial trajectory
# ps_values_ini = post_aghf.first_result.sol[0, :].reshape(-1, 1)
ps_values_ini = pset.init_ps_values
# ipdb.set_trace()
q_nodes_ini, qd_nodes_ini, qdd_nodes_ini = post_aghf.get_q_qd_qdd(ps_values_ini, pset.cheb_t)
U_nodes_ini = post_aghf.compute_u_matrix(q_nodes_ini, qd_nodes_ini, qdd_nodes_ini)

if (N == 1):
    U_nodes_ini = U_nodes_ini.reshape(-1, 1)

X_aghf_ini_t, _ = post_aghf.get_X_Xd_spec_t(ps_values_ini, t_interp)

# post processing: compute u^2
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)

if (N == 1):
    U_sol = U_sol.reshape(-1, 1)

X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# Uncomment this block to plot the quantities along the s-span
# action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
#     u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)
# plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec,`` 
#     norm_dps_values_ds_vec, u_sq_vec, real_s_span)


# post processing: forward simulate the AGHF solution
k_pos = 100
k_vel = 100
method_name_int = 'BDF'
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
x0 = post_aghf.X0
t_simul = [t_interp[0], t_interp[-1]]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=method_name_int, t_eval=t_interp)
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)


# post processing: plotting
if do_plot:

    num_cols = 4
    num_rows = math.ceil(post_aghf.N / num_cols)

    # plot solution trajectories
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
        ax.legend()

    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)


    plt.tight_layout()
    plt.savefig(os.path.join(fp_plots, f"trajectory_N={int(N)}.png"))

    # plot initial trajectories
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(t_interp, X_aghf_ini_t[:, ii], label=f'AGHF initial solution q_{ii+1}')
        ax.legend()

    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)


    plt.tight_layout()
    plt.savefig(os.path.join(fp_plots, f"initial_trajectory_N={int(N)}.png"))

    # plot velocities
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        idx = ii + post_aghf.N
        ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
        ax.legend()
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(fp_plots, f"velocity_N={int(N)}png"))

    # plot initial u
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.scatter(chebnodes, U_nodes_ini[:, ii], label=f'initial u{ii}: extracted from AGHF solution')
        ax.legend()

        ax.axhline(y=-u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        ax.axhline(y=u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)

        for node in chebnodes:
            ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(fp_plots, f"initial_u_N={int(N)}.png"))

    # plot u
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
        ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
        ax.legend()

        ax.axhline(y=-u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)
        ax.axhline(y=u_max[ii][0], linestyle="dashed", color="red", linewidth=0.5)

        for node in chebnodes:
            ax.axvline(x=node, linestyle="dashed", color="black", linewidth=0.5)
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(fp_plots, f"u_N={int(N)}.png"))

    norm_u_real = np.sum(U_actual * U_actual, axis=1)
    u_sq_real = dt * np.sum(norm_u_real)
    print("u^2 real when using a controller: ", u_sq_real)
