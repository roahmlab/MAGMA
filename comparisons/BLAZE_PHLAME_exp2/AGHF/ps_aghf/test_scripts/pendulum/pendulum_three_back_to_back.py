# Run three back-to-back AGHF problems with the end state of one problem being the beginning of the next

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
import math

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
from scipy.io import savemat, loadmat

p = 199
k = 1000000.0
c_cons = 80
k_cons = 1_000_000_000
# k_controller = 100
do_plot = True
s_max = 1.0

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)

abs_tol = 1e-4
rel_tol = 1e-4
timeout = 200
print_debug = False
ns_points = int(50)
run_name = "no_run"
method_name = "cvode"
max_steps = 1e8
dt = 1e-2  # for integrating the u2

N = 2
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
FP_URDF = os.path.abspath(os.path.join(os.getcwd(), "..", "AGHF_comparisons/urdfs/pendulums/pen-2.urdf"))
FOLDER_SCENARIOS = os.path.abspath(os.path.join(os.getcwd(), "..", "AGHF_comparisons/pendulum_saved_worlds"))
# SCENARIO_IDX = 65
SCENARIO_NAME = f"scenario_pendulum_swingup_n_links=2"
FP_SCENARIO = os.path.join(FOLDER_SCENARIOS, f"{SCENARIO_NAME}.mat")

data_scenario = loadmat(FP_SCENARIO)
q_traj_full = data_scenario['q_traj'].astype(dtype=np.double, order='F')
num_points = q_traj_full.shape[0]
split_indices = [int(num_points / 3), int(2 * num_points / 3)]

# Extract start and end positions for each AGHF problem
q_start = q_traj_full[0, :].reshape(N, 1)
q1_end = q_traj_full[split_indices[0], :].reshape(N, 1)
q2_end = q_traj_full[split_indices[1], :].reshape(N, 1)
q_end = q_traj_full[-1, :].reshape(N, 1)

# Assuming zero velocities at intermediate points (adjust if qd_traj is available)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd1_end = np.zeros((N, 1))
qd2_end = np.zeros((N, 1))
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

# Define initial and final states for each AGHF problem
x0_list = []
xf_list = []
q_traj_list = []

# First AGHF problem
x0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F')
xf1 = np.concatenate((q1_end, qd1_end)).astype(dtype=np.double, order='F')
x0_list.append(x0)
xf_list.append(xf1)
q_traj_list.append(q_traj_full[:split_indices[0]+1, :])  # Include up to q1_end

# Second AGHF problem
x0_2 = xf1
xf2 = np.concatenate((q2_end, qd2_end)).astype(dtype=np.double, order='F')
x0_list.append(x0_2)
xf_list.append(xf2)
q_traj_list.append(q_traj_full[split_indices[0]:split_indices[1]+1, :])  # From q1_end to q2_end

# Third AGHF problem
x0_3 = xf2
xf3 = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F')
x0_list.append(x0_3)
xf_list.append(xf3)
q_traj_list.append(q_traj_full[split_indices[1]:, :])  # From q2_end to the end

# Output the values of initial and final states
for i in range(3):
    print(f"Initial state x0_{i+1}:")
    print(x0_list[i])
    print(f"Final state xf_{i+1}:")
    print(xf_list[i])

# Run AGHF problems
results = []
for i in range(3):
    print(f"Running AGHF problem {i+1}...")
    pset = ParameterSetBase(
        p=p,
        N=N,
        X0=x0_list[i],
        Xf=xf_list[i],
        name=run_name,
        s_max=s_max,
        k=k,
        abs_tol=abs_tol,
        rel_tol=rel_tol,
        method_name=method_name,
        max_steps=max_steps,
        ns_points=ns_points,
        j_type=j_type,
        fp_urdf=FP_URDF,
        scenario_name=SCENARIO_NAME,
        q_traj=q_traj_list[i]  # Pass the segment of q_traj corresponding to this AGHF problem
    )
    result = Experiment.run_single_static(pset=pset, timeout=timeout, use_jacobian=True, print_debug=False)
    print(f"Finished solving AGHF problem {i+1} in: {result.t_solve} seconds.")
    results.append(result)

# Post-processing for each AGHF problem
post_aghf_list = []
for i, result in enumerate(results):
    post_aghf = PostAghf(result)  # This class has the functionality to compute things along the s-span
    post_aghf_list.append(post_aghf)

# Obtain the final solution for each AGHF problem
dt = 1e-2  # Time step for integration
t_interp_total = []
solution_y_total = []
U_sol_total = []
U_actual_total = []
X_aghf_t_total = []
norm_u_real_total = []
for i, post_aghf in enumerate(post_aghf_list):
    sol = results[i].sol
    ps_values = sol[-1, :]
    t_interp = np.linspace(-1, 1, int((2 / dt) + 1))
    t_interp_total.append(t_interp + i * 2)  # Shift time for plotting

    # Compute u_sq of the AGHF solution
    q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
    U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
    X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
    u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
    print(f"u^2 of the AGHF solution {i+1}: ", u_sq_aghf)
    U_sol_total.append(U_sol)
    X_aghf_t_total.append(X_aghf_t)

    # Forward simulate the AGHF solution
    k_pos = 100
    k_vel = 100
    method_name_int = 'BDF'  # RK45
    lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp - i * 2, post_aghf.model,
                                               X_aghf_t, t_interp - i * 2, k_pos,
                                               k_vel)
    x0 = post_aghf.X0
    t_simul = [t_interp[0] - i * 2, t_interp[-1] - i * 2]
    solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method=method_name_int, t_eval=t_interp - i * 2)

    # get actual u
    U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

    for ii in range(solution.y.shape[1]):
        # print(f"{ii} / {solution.y.shape[1]}")
        U_actual[ii, :] = get_u_curr(solution.t[ii], solution.y[:, ii], U_sol, t_interp - i * 2,
                                     post_aghf.model, X_aghf_t, t_interp - i * 2, k_pos, k_vel)

    U_actual_total.append(U_actual)
    solution_y_total.append(solution.y)

    norm_u_real = np.sum(U_actual * U_actual, axis=1)
    u_sq_real = dt * np.sum(norm_u_real)
    print(f"u^2 real when using a controller {i+1}: ", u_sq_real)

    # obtain the inf norm
    x_right_sol = solution.y[:, -1].reshape(-1, 1)
    xf = xf_list[i]
    dif_bc = xf - x_right_sol
    dif_pos = xf[:N, 0] - x_right_sol[:N, 0]
    dif_vel = xf[N:, 0] - x_right_sol[N:, 0]

    inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
    inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
    inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

    print(f"Inf norm all for AGHF problem {i+1}: ", inf_norm_all)
    print(f"Inf norm pos for AGHF problem {i+1}: ", inf_norm_pos)
    print(f"Inf norm vel for AGHF problem {i+1}: ", inf_norm_vel)

# Plotting trajectories, velocities, and inputs for all three AGHF problems
if do_plot:
    # Calculate number of rows needed
    num_cols = 2
    num_rows = math.ceil(N / num_cols)

    # Plot all trajectories (q)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(N):
        ax = axs[ii]
        for i in range(3):
            t_interp = t_interp_total[i]
            solution_y = solution_y_total[i]
            X_aghf_t = X_aghf_t_total[i]
            ax.plot(t_interp, solution_y[ii, :], label=f'Integrated Trajectory, q_{ii+1}, AGHF {i+1}')
            ax.plot(t_interp, X_aghf_t[:, ii], '--', label=f'AGHF solution q_{ii+1}, AGHF {i+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig("/mnt/c/Users/Kyree/desktop/RA/AGHF/tmp/no_obs_double_pendulum_trajectories_all.png")

    # Plot all velocities (qd)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(N):
        ax = axs[ii]
        idx = ii + N  # Adjusted index for the second set of trajectories
        for i in range(3):
            t_interp = t_interp_total[i]
            solution_y = solution_y_total[i]
            X_aghf_t = X_aghf_t_total[i]
            ax.plot(t_interp, solution_y[idx, :], label=f'Integrated Trajectory qd_{ii+1}, AGHF {i+1}')
            ax.plot(t_interp, X_aghf_t[:, idx], '--', label=f'AGHF solution qd_{ii+1}, AGHF {i+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig("/mnt/c/Users/Kyree/desktop/RA/AGHF/tmp/no_obs_double_pendulum_velocities_all.png")

    # plot u at each joint
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()
    for ii in range(N):
        ax = axs[ii]
        for i in range(3):
            t_interp = t_interp_total[i]
            U_actual = U_actual_total[i]
            U_sol = U_sol_total[i]
            ax.plot(t_interp, U_actual[:, ii], label=f'u{ii+1}: Actual/real, AGHF {i+1}')
            ax.plot(t_interp, U_sol[:, ii], '--', label=f'u{ii+1}: extracted from AGHF solution, AGHF {i+1}')
        ax.legend()
    for ax in axs[N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig("/mnt/c/Users/Kyree/desktop/RA/AGHF/tmp/no_obs_double_pendulum_input_all.png")

plt.show()
