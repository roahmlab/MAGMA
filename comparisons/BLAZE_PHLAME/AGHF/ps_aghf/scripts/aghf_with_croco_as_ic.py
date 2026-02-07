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
from ps_aghf.plotting import plot_along_s_span_from_vecs
from ps_aghf.plotting import plot_along_s_span
from ps_aghf.plotting import print_results
from ps_aghf.utils import load_from_pickle
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
from ps_aghf.control_extraction import compute_u_matrix_static
from scipy.integrate import solve_ivp


import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import pinocchio as pin

fp_croco = os.path.join(os.getcwd(), "temp_storage_croco", "expe_pendulum_swingup_small_batch", 
                         "ps-aghf_n-links=5-trail=1-dt=0.01.pkl")
result_dict = load_from_pickle(fp_croco)

x0 = result_dict['x0']
X_spec_t = result_dict['X']
U_sol = result_dict['U']
# concatenate the last row of U_sol to U_sol
U_sol = np.concatenate((U_sol, U_sol[-1, :].reshape(1, -1)), axis=0)
dt_croco = result_dict['dt']
num_points = int((2 / dt_croco) + 1) 
t = np.linspace(-1, 1, num_points)
ipdb.set_trace()

# Parameters for the AGHF
dt = 1e-3 # just for obtaining a curve \forall t
p = 30
print("degree of the polynomial p: ", p)
N = 5
abs_tol = 1e-4
rel_tol = 1e-4
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi/2
Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi/2
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
method_name = "cvode"
max_steps = 1e8
ns_points = int(1e2)
timeout = 10
# NOTE: important parameters
k = 1e6
s_max = 1e-2
name = "first_run"

pset = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=name, s_max=s_max, k=k, abs_tol=abs_tol, 
                          rel_tol=rel_tol, method_name=method_name, max_steps=max_steps, ns_points=ns_points,
                          j_type=j_type, fp_urdf=fp_urdf)
# interpolate croco solution to get the PS values
X_interp = interpolate_matrix(X_spec_t, t, pset.cheb_t)
# # Override initial values
pset.init_ps_values = pset.decode(X_interp)

# # Compute Q, Qd for the initial guess chebyshev polynomial and compare it to Crocoddyl's
t_interp = np.linspace(-1, 1, int((2 / dt) + 1) )
q_ini, qd_ini, qdd_ini = pset.get_q_qd_qdd(pset.init_ps_values, t_interp)
model = pin.buildModelFromUrdf(pset.fp_urdf)
tau = compute_u_matrix_static(q_ini, qd_ini, qdd_ini, model)
norm_u_real = np.sum(tau * tau, axis=1)
u_sq = dt * np.sum(norm_u_real)
print("u^2 of the initial condition: ", u_sq)
# ipdb.set_trace()

# fig_1, axs_1 = plt.subplots(N)
# for ii in range(N):
#     axs_1[ii].plot(t, X_spec_t[:, ii], label=f"q_{ii+1}croco")
#     axs_1[ii].plot(t_interp, q_ini[:, ii], label=f"q_{ii+1}aghf")
#     axs_1[ii].legend()

# fig_1, axs_1 = plt.subplots(N)
# for ii in range(N):
#     axs_1[ii].plot(t, X_spec_t[:, ii+N], label=f"qd_{ii+1}croco")
#     axs_1[ii].plot(t_interp, qd_ini[:, ii], label=f"qd_{ii+1}aghf")
#     axs_1[ii].legend()

# plt.show()
# ipdb.set_trace()

result = Experiment.run_single_static(pset=pset, timeout=timeout)
sol = result.sol
print(f"Solve time: {result.t_solve} seconds.")
post_aghf = PostAghf(result)

# fake sol just to plot the initial guess
# sol = np.zeros(shape=(1, pset.p+1, pset.N*2))
# sol[0, :, :] = pset.encode(pset.init_ps_values)

# action_functional_vec_1, vel_dif_vec_1, accel_dif_vec_1, norm_dps_values_ds_vec_1, \
#                u_sq_vec_1, real_s_span_1, Q_mat_1, Qd_mat_1, Qdd_mat_1, U_mat_1 = post_aghf.compute_along_s(dt, sol)

# # q1_interp = Q_mat_1[0, :, 0]

# # plt.plot(t_interp, q1_interp)
# # plt.plot(t, X_spec_t[:, 0])
# # plt.show()

# fig_1, axs_1 = plt.subplots(N)
# for ii in range(N):
#     axs_1[ii].plot(t, X_spec_t[:, ii], label="croco")
#     axs_1[ii].plot(t_interp, Q_mat_1[0, :, ii], label="aghf ini")
#     axs_1[ii].plot(t_interp, Q_mat_1[-1, :, ii], label="aghf fin")
#     axs_1[ii].legend()

# fig_1, axs_1 = plt.subplots(N)
# for ii in range(N):
#     axs_1[ii].plot(t, X_spec_t[:, ii+N], label="croco")
#     axs_1[ii].plot(t_interp, Qd_mat_1[0, :, ii], label="aghf ini")
#     axs_1[ii].plot(t_interp, Qd_mat_1[-1, :, ii], label="aghf fin")
#     axs_1[ii].legend()

# # U_sol_ini_aghf = U_mat_1[0, :, :]
# fig, axs = plt.subplots(N)
# for ii in range(N):
#     axs[ii].plot(t, U_sol[:, ii], label="croco")
#     axs[ii].plot(t_interp, U_mat_1[0, :, ii], label="aghf-ini")
#     axs[ii].plot(t_interp, U_mat_1[-1, :, ii], label="aghf-fin")
#     axs[ii].legend()
# plt.tight_layout()
# plt.show()

# print("vel dif ini: ", vel_dif_vec_1[0])
# print("vel dif fin: ",vel_dif_vec_1[-1])
# print("accel dif ini: ", accel_dif_vec_1[0])
# print("accel dif fin: ", accel_dif_vec_1[-1])
# print("action functional ini: ", action_functional_vec_1[0])
# print("action functional fin: ", action_functional_vec_1[-1])
# print("norm dps values ds ini: ", norm_dps_values_ds_vec_1[0])
# print("norm dps values ds fin: ", norm_dps_values_ds_vec_1[-1])
# print("u_sq ini: ", u_sq_vec_1[0])
# print("u_sq fin: ", u_sq_vec_1[-1])


# Let us try forward simulating the AGHF solution that used as initial trajectory the Crocoddyl solution
ps_values = sol[-1, :]
q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t_interp)
U_sol = post_aghf.compute_u_matrix(q, qd, qdd)
X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
u_sq_aghf, _ = post_aghf.compute_u_sq(q, qd, qdd, dt)
print("u^2 of the AGHF solution: ", u_sq_aghf)

X_aghf_t, _ = post_aghf.get_X_Xd_spec_t(ps_values, t_interp)
k_pos = 10
k_vel = 10
lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, U_sol, t_interp, post_aghf.model, 
                                           X_aghf_t, t_interp, k_pos,
                                           k_vel)
x0 = post_aghf.X0
t_simul = [ t_interp[0], t_interp[-1] ]
solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t_interp)

# Plot all states (q,)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
for ii, ax in enumerate(axs):
    ax.plot(solution.t, solution.y[ii, :], label=f'Integrated Trajectory, q_{ii+1}')
    ax.plot(t_interp, X_aghf_t[:, ii], label=f'AGHF solution q_{ii+1}')
    ax.plot(t, X_spec_t[:, ii], label=f"croco q_{ii+1}")
    ax.legend()
plt.tight_layout()

# Plot all velocities (qd)
fig, axs = plt.subplots(post_aghf.N, 1, figsize=(10, 6*post_aghf.N))
for ii, ax in enumerate(axs):
    idx = ii + post_aghf.N  # Adjusted index for the second set of trajectories
    ax.plot(solution.t, solution.y[idx, :], label=f'Integrated Trajectory qd_{ii+1}')
    ax.plot(t_interp, X_aghf_t[:, idx], label=f'AGHF solution qd_{ii+1}')
    ax.plot(t, X_spec_t[:, ii+N], label=f"croco qd_{ii+1}")
    ax.legend()
plt.tight_layout()

# get actual u
U_actual = np.zeros(shape=(t_interp.shape[0], post_aghf.N))

for ii in range(solution.y.shape[1]):
    # print(f"{ii} / {solution.y.shape[1]}")
    U_actual[ii, :] = get_u_curr(t_interp[ii], solution.y[:, ii], U_sol, t_interp, 
                                 post_aghf.model, X_aghf_t, t_interp, k_pos, k_vel)
norm_u_real = np.sum(U_actual * U_actual, axis=1)
u_sq_real = dt * np.sum(norm_u_real)
# print("u_sq_aghf: ", u_sq_aghf)
print("u^2 real when using a controller: ", u_sq_real)
# plt.show()
# ipdb.set_trace()