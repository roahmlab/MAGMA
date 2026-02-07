# run aghf pendulum with a single obstacle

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

# Parameters
p = 199
k = 1000000.0
c_cons = 80
k_cons = 1_000_000_000
do_plot = True
s_max = 1.0
abs_tol = 1e-4
rel_tol = 1e-4
timeout = 200
ns_points = int(1e2)
run_name = "no_run"
method_name = "cvode"
max_steps = 1e8
dt = 1e-2  # Time step for integrating the control input

N = 2  # Number of pendulum links (for double pendulum)
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
FP_URDF = '/mnt/c/Users/Kyree/desktop/RA/AGHF/AGHF_comparisons/urdfs/pendulums/pen-2.urdf'

# Update the scenario file path with the newly created .mat file
FOLDER_SCENARIOS = '/mnt/c/Users/Kyree/desktop/RA/AGHF/AGHF_comparisons/pendulum_saved_worlds'
SCENARIO_NAME = 'scenario_pendulum_swingup_n_links=2_obstacle'
FP_SCENARIO_IDX = os.path.join(FOLDER_SCENARIOS, f"{SCENARIO_NAME}.mat")

# Load the .mat file data
data_scenario = loadmat(FP_SCENARIO_IDX)
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

# Load the obs_mat_values which contains obstacle positions and radii
obs_mat_values = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')

# Combine position and velocity into state vectors
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
x0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F')
xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F')

# Print loaded obstacle information for debugging
print(f"Loaded obstacle matrix:\n {obs_mat_values}")

# Initialize parameter set with obstacle data
pset = ParameterSetActivatedSimpleSphere(
    p=p, N=N, X0=x0, Xf=xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, 
    rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points, 
    j_type=j_type, fp_urdf=FP_URDF, c_cons=c_cons, k_cons=k_cons, 
    obs_mat=obs_mat_values, scenario_name=SCENARIO_NAME, q_traj=q_traj
)

# Run AGHF to solve for the optimal trajectory
result = Experiment.run_single_static(pset=pset, timeout=timeout, use_jacobian=True, print_debug=False)

print(f"Finished solving in: {result.t_solve} seconds.")
sol = result.sol
post_aghf = PostAghf(result)  # This class computes various quantities along the s-span

# Interpolation time points
t_interp = np.linspace(-1, 1, int((2 / dt) + 1))

# Get the optimal solution
q, qd, qdd = post_aghf.get_q_qd_qdd(sol[-1, :], t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(sol[-1, :], t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# Forward simulate the AGHF solution using the controller
k_pos = 10
k_vel = 10
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)

x0 = post_aghf.X0
t_simul = [t_interp[0], t_interp[-1]]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='BDF', t_eval=t_interp)

# Compute actual control input (u) for forward simulated solution
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))
for ii in range(solution.y.shape[1]):
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)

# Plot results (optional, can be omitted if plotting is not needed)
if do_plot:
    num_cols = post_aghf.N
    num_rows = math.ceil(post_aghf.N / num_cols)

    # Plot joint trajectories
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, solution.y[ii, :], label=f'Integrated q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF q_{ii+1}')
        ax.legend()
    plt.tight_layout()
    plt.savefig("/mnt/c/Users/Kyree/desktop/RA/AGHF/tmp/yes_obs_double_pendulum_trajectories.png")

    # Plot velocities
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        idx = ii + post_aghf.N
        ax = axs[ii]
        ax.plot(solution.t, solution.y[idx, :], label=f'Integrated qd_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF qd_{ii+1}')
        ax.legend()
    plt.tight_layout()
    plt.savefig("/mnt/c/Users/Kyree/desktop/RA/AGHF/tmp/yes_obs_double_pendulum_velocities.png")

    # Plot control inputs (u)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual')
        ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: AGHF')
        ax.legend()
    plt.tight_layout()
    plt.savefig("/mnt/c/Users/Kyree/desktop/RA/AGHF/tmp/yes_obs_double_pendulum_inputs.png")

# Compute norm of control inputs
norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
print("u^2 real with controller: ", u_sq_real)

# Compute inf norm for the boundary condition differences
x_right_sol = solution.y[:, -1].reshape(-1, 1)
dif_bc = xf - x_right_sol
dif_pos = xf[:N, 0] - x_right_sol[:N, 0]
dif_vel = xf[N:, 0] - x_right_sol[N:, 0]
inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

print("Inf norm (all): ", inf_norm_all)
print("Inf norm (position): ", inf_norm_pos)
print("Inf norm (velocity): ", inf_norm_vel)

# Store data in a .mat file for further analysis
data_mat = {
    "q_traj": solution.y[0:N, :],
    "solution_y": solution.y,
    "solution_t": solution.t,
    "U_sol": U_sol,
    "U_actual": U_actual,
    "obs_mat_values": obs_mat_values.T,  # Transposed for saving
}

# Save the result (optional, can be customized)
fp_mat = os.path.join(FOLDER_SCENARIOS, "pendulum_test_with_obstacle_result.mat")
savemat(fp_mat, data_mat)

plt.show()
