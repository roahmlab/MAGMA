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
import ipdb


p = 8
k = 10_000_000_000
c_cons = 1
k_cons = 1_000_000
k_controller = 10
do_plot = False
s_max = 0.1

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)
print("c_cons: ", c_cons)
print("k_cons: ", k_cons)

abs_tol = 1e-4
rel_tol = 1e-4
timeout = 200
set_obstacles = False
print_debug = False
ns_points = int(1e2)
run_name = "simple-run-Digit"
method_name = "cvode"
max_steps = 1e8
dt = 1e-2 # for integrating the u2

N = 22
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf" ) )
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )
SCENARIO_IDX = 1
FP_SCENARIO_IDX = os.path.join(FOLDER_SCENARIOS, f"scenario_{SCENARIO_IDX}.mat")

data_scenario = loadmat(FP_SCENARIO_IDX)
obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T 
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')

# q_traj[1 : -1, :] = q_traj[ 1: -1, :] + np.random.uniform(0, 0.01, size=(198, 22))
t_temp = np.linspace(0, 2, 198)
dist = np.sin((np.pi/2)*t_temp) * 0.1
res = np.ones((198, 22)) * dist.reshape(-1, 1)

# ipdb.set_trace()

q_traj[1 : -1, :] = q_traj[ 1: -1, :] + res


q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

# Store this scenario_1 randomized
new_scenario = {
    "obs_mat_values": obs_mat.reshape(4, -1),
    "q_traj": q_traj,
    "qd_start": qd_start,
    "qd_end": qd_end,
}
savemat(os.path.join(FOLDER_SCENARIOS, "pre_scenario_1_dist.mat"), new_scenario)
# ipdb.set_trace()

# raise

pset = ParameterSetActivatedSimpleSphere(p=p, N=N, X0=x0, Xf=xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                         max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=FP_URDF, c_cons=c_cons, k_cons=k_cons, obs_mat=obs_mat,
                                         scenario_idx=SCENARIO_IDX, q_traj=q_traj)

result = Experiment.run_single_static(pset=pset, timeout=timeout, use_jacobian=True, print_debug=False)


print(f"Finished solving in: {result.t_solve} seconds.")
# raise
sol = result.sol
post_aghf = PostAghf(result) # This class has the functionality to compute things along the s-span

# Uncommnet this block to plot the quantities along the s-span
#### -------------- /#####
# action_functional_vec, vel_dif_vec, accel_dif_vec, norm_dps_values_ds_vec, \
#                u_sq_vec, real_s_span, Q_mat, Qd_mat, Qdd_mat, U_mat = post_aghf.compute_along_s(dt, sol)

# plot_along_s_span_from_vecs(action_functional_vec, vel_dif_vec, accel_dif_vec, 
#                                 norm_dps_values_ds_vec, u_sq_vec, real_s_span, Q_mat, 
#                                 Qd_mat, Qdd_mat, U_mat, result, post_aghf)
#### -------------- /#####

# Obtain the final solution
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )


# Compute u_sq of the aghf solution
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# Forward simulate the AGHF solution
k_pos = 10
k_vel = 10
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos,
                                           k_vel)
x0 = post_aghf.X0
t_simul = [ t_interp[0], t_interp[-1] ]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t_interp)

# get actual u
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    # print(f"{ii} / {solution.y.shape[1]}")
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
        
# Calculate number of rows needed
num_cols = 4
num_rows = math.ceil(post_aghf.N / num_cols)

if do_plot:
    # Plot all trajectories (q)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

    # Plot all velocities (qd)
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()  # Flatten the array of axes for easy iteration
    for ii in range(post_aghf.N):
        ax = axs[ii]
        idx = ii + post_aghf.N  # Adjusted index for the second set of trajectories
        ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
        ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
        ax.legend()
    # Remove empty subplots
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

    # plot u at each joint
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    # ipdb.set_trace()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
        ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
        ax.legend()
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()

norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
# print("u_sq_aghf: ", u_sq_aghf)
print("u^2 real when using a controller: ", u_sq_real)

# obtain the inf norm
x_right_sol = solution.y[:, -1].reshape(-1, 1)
dif_bc = xf - x_right_sol
dif_pos = xf[:N, 0] - x_right_sol[:N, 0]
dif_vel = xf[N : , 0] - x_right_sol[N : , 0]


# ipdb.set_trace()
inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

print("Inf norm all: ", inf_norm_all)
print("Inf norm pos: ", inf_norm_pos)
print("Inf norm vel: ", inf_norm_vel)

# Store in a mat file so we can check obstacle collision
data_mat = {
    "q_traj_fwd": solution.y[0:N, :],
    "solution_y": solution.y,
    "solution_t": solution.t,
    "U_sol": U_sol,
    "U_actual": U_actual,
    "obstacles": obs_mat,
}

# fp_mat = os.path.join(os.getcwd(), "test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat")
# savemat(fp_mat, data_mat)

plt.show()

