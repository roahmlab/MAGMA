# run double pendulum with obstacle in the way

from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt

from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr

p = 199 # TODO: what is the meaning of p
k = 1000000.0
c_cons = 80
k_cons = 1_000_000_000
do_plot = True
s_max = 1.0

print("Parameters: ")
print("p: ", p)
print("s_max: ", s_max)
print("k: ", k)

abs_tol = 1e-4
rel_tol = 1e-4
timeout = 200
ns_points = 50
run_name = "pearllin-pendulum-run"
method_name = "cvode"
max_steps = 1e8
dt = 1e-2

N = 2
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.join(os.getcwd(), "..", f"AGHF_comparisons/urdfs/pendulums/pen-2.urdf")
folder_scenarios = os.path.join(os.getcwd(), "..", "AGHF_comparisons/pendulum_saved_worlds/pearllin")
scenario_name = f"scenario_3_with_obs"
scenario_file = os.path.join(folder_scenarios, f"{scenario_name}.mat")

data_scenario = loadmat(scenario_file)

# obstacle
obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T 
print("obs_mat: ", obs_mat)
# q
q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
# qdot
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
# x = [q,qdot]
x0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F')
xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F')


# set parameters, solve the AGHF
pset = ParameterSetActivatedSimpleSphere(p=p, N=N, X0=x0, Xf=xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                         max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, c_cons=c_cons, k_cons=k_cons, obs_mat=obs_mat,
                                         scenario_name=scenario_name, q_traj=q_traj)

result = Experiment.run_single_static(pset=pset, timeout=timeout, use_jacobian=True, print_debug=False)

print(f"Finished solving in: {result.t_solve} seconds")

sol = result.sol
post_aghf = PostAghf(result)
ps_values = sol[-1, :]
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )

# post processing: compute u^2
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

# post processing: forward simulate the AGHF solution
k_pos = 100 # TODO: what do these mean?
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
num_cols = 4
num_rows = math.ceil(post_aghf.N / num_cols)

if do_plot:
    # plot trajectories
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
    plt.savefig(os.path.join(os.getcwd(), f"test_scripts/pendulum/plots/{scenario_name}_trajectory.png"))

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
    plt.savefig(os.path.join(os.getcwd(), f"test_scripts/pendulum/plots/{scenario_name}_velocities.png"))

    # plot u
    fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6*num_rows))
    axs = axs.flatten()
    for ii in range(post_aghf.N):
        ax = axs[ii]
        ax.plot(solution.t, U_actual[:, ii], label=f'u{ii}: Actual/real')
        ax.plot(solution.t, U_sol[:, ii], label=f'u{ii}: extracted from AGHF solution')
        ax.legend()
    for ax in axs[post_aghf.N:]:
        fig.delaxes(ax)
    plt.tight_layout()
    plt.savefig(os.path.join(os.getcwd(), f"test_scripts/pendulum/plots/{scenario_name}_u.png"))

norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
print("u^2 real when using a controller: ", u_sq_real)

# post processing: obtain the inf norm
x_right_sol = solution.y[:, -1].reshape(-1, 1) # TODO: what is this??
dif_bc = xf - x_right_sol
dif_pos = xf[:N, 0] - x_right_sol[:N, 0]
dif_vel = xf[N : , 0] - x_right_sol[N : , 0]

inf_norm_all = np.linalg.norm(dif_bc, ord=np.inf)
inf_norm_pos = np.linalg.norm(dif_pos, ord=np.inf)
inf_norm_vel = np.linalg.norm(dif_vel, ord=np.inf)

print("Inf norm all: ", inf_norm_all)
print("Inf norm pos: ", inf_norm_pos)
print("Inf norm vel: ", inf_norm_vel)
