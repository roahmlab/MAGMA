# import aghf_pybind
from ps_aghf.cheb import Cheb
# from ps_aghf.aghf import Aghf

import math

from ipdb import set_trace
import numpy as np
import matplotlib.pyplot as plt
import os
import pinocchio as pin
from scipy.io import savemat, loadmat

p = 7
N = 7

scenario_idx = 3

base_dir  = os.path.join(os.path.dirname(__file__), "..")

folder_scenarios = os.path.abspath( os.path.join( base_dir, "../AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_constrained_no_obs" ) )
fp_urdf = os.path.abspath( os.path.join( base_dir, "urdfs/kinova-gen3/kinova.urdf" ) )

# concatenate a base string with a number
scenario_name = f"kinova_no_obs_scene_{scenario_idx}"

fp_mat = os.path.join(folder_scenarios, f"{scenario_name}.mat")
data_scenario = loadmat(fp_mat)

# breakpoint()

# if data_scenario.get('obs_mat_values') is not None:
#     obstacles = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F')
#     n_obstacles = obstacles.shape[1]
# else:
#     n_obstacles = 0
#     obstacles = None

q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
N = q_traj.shape[1]
q_start = q_traj[0, :].reshape(N, 1)
q_end = q_traj[-1, :].reshape(N, 1)
qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')


cheb = Cheb(p, N, X0, Xf)
init_ps_values = cheb.generate_ps_traj_line()
min_val_acc = 10
# init_ps_values = cheb.generate_ps_traj_min_accel_v3(min_val_acc)
t = np.linspace(-1, 1, 200)
q, qd, qdd = cheb.get_q_qd_qdd(init_ps_values, t)

j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
model = pin.buildModelFromUrdf(fp_urdf)
data = model.createData()
n_samples = q.shape[0]

# breakpoint()
u = np.zeros((n_samples, N))
for ii in range(n_samples):
    u[ii,:] = pin.rnea(model, data, q[ii, :], qd[ii, :], qdd[ii, :])


## Checking to see if when you fit a larger polynomial to the initial guess, you get a similar trajectory
p_higher = 11
cheb_higher = Cheb(p_higher, N, X0, Xf)
fit_init_traj = cheb_higher.generate_ps_traj_from_q_traj(q)
q_fit, qd_fit, qdd_fit = cheb_higher.get_q_qd_qdd(fit_init_traj, t)

q_init_ps, qd_init_ps, qdd_init_ps = cheb.get_q_qd_qdd(init_ps_values, cheb.cheb_t)
q_higher_init_ps, qd_higher_init_ps, qdd_higher_init_ps = cheb_higher.get_q_qd_qdd(fit_init_traj, cheb_higher.cheb_t)

# breakpoint()
num_rows = 2
num_cols = 4

# Plot all trajectories (q)
fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
axs = axs.flatten()  # Flatten the array of axes for easy iteration
for ii in range(N):
    ax = axs[ii]
    ax.plot(t, q[:, ii], label=f'OG Trajectory, q_{ii+1}')
    ax.plot(t, q_fit[:, ii], label=f'Fit Trajectory, q_{ii+1}')
    # breakpoint()
    ax.plot(cheb.cheb_t, q_init_ps[:, ii],'-x', label=f'OG PS Nodes, q_{ii+1}')
    ax.plot(cheb_higher.cheb_t, q_higher_init_ps[:, ii],'-o', label=f'Fit PS Nodes, q_{ii+1}')
    ax.legend()
# Remove empty subplots
for ax in axs[N:]:
    fig.delaxes(ax)
plt.tight_layout()
# plt.savefig("init_guess_q.png")


# Plot all velocities (qd)
fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
axs = axs.flatten()  # Flatten the array of axes for easy iteration
for ii in range(N):
    ax = axs[ii]
    idx = ii  # Adjusted index for the second set of trajectories
    ax.plot(t, qd[:, ii], label=f'Integrated Trajectory qd_{ii+1}')
    ax.plot(t, qd_fit[:, ii], label=f'Fit Trajectory, qd_{ii+1}')
    ax.plot(cheb.cheb_t, qd_init_ps[:, ii],'-x', label=f'OG PS Nodes, qd_{ii+1}')
    ax.plot(cheb_higher.cheb_t, qd_higher_init_ps[:, ii],'-o', label=f'Fit PS Nodes, qd_{ii+1}')
    ax.legend()
# Remove empty subplots
for ax in axs[N:]:
    fig.delaxes(ax)
plt.tight_layout()
plt.savefig("init_guess_qd.png")

fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
axs = axs.flatten()  # Flatten the array of axes for easy iteration
for ii in range(N):
    ax = axs[ii]
    idx = ii  # Adjusted index for the second set of trajectories
    ax.plot(t, qdd[:, ii], label=f'Integrated Trajectory qdd_{ii+1}')
    ax.plot(t, qdd_fit[:, ii], label=f'Fit Trajectory, qdd_{ii+1}')
    ax.plot(cheb.cheb_t, qdd_init_ps[:, ii],'-x', label=f'OG PS Nodes, qdd_{ii+1}')
    ax.plot(cheb_higher.cheb_t, qdd_higher_init_ps[:, ii],'-o', label=f'Fit PS Nodes, qdd_{ii+1}')
    ax.legend()
# Remove empty subplots
for ax in axs[N:]:
    fig.delaxes(ax)
plt.tight_layout()

# # Plot u at each joint
# fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
# axs = axs.flatten()
# for ii in range(N):
#     ax = axs[ii]
#     ax.plot(t, u[:, ii], label=f'u{ii}: Actual/real')
#     ax.legend()
# for ax in axs[N:]:
#     fig.delaxes(ax)
# plt.tight_layout()
# plt.savefig("init_guess_u.png")

# plt.plot(t, qdd[:, 1])
plt.show()


# set_trace()