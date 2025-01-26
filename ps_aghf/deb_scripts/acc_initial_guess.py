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
import ipdb

<<<<<<< HEAD

p = 3
N = 2
=======
p = 9
N = 6
>>>>>>> d3cdac2bb81a38cfee3e41ea0edf7ce2ee57bc56
X0 = np.zeros((2*N, 1))
X0[0] = -np.pi / 2
# X0[4] = 1
Xf = np.zeros((2*N, 1))
Xf[0] = np.pi / 2
# Xf[4] = -1

cheb = Cheb(p, N, X0, Xf)
# init_ps_values = cheb.generate_ps_traj_line()
min_val_acc = 4

init_ps_values = cheb.generate_ps_traj_min_accel_v3(min_val_acc)
ipdb.set_trace()
t = np.linspace(-1, 1, 200)
q, qd, qdd = cheb.get_q_qd_qdd(init_ps_values, t)

base_dir = os.path.join(os.path.dirname(__file__), "..")
fp_urdf = os.path.join(base_dir, f"urdfs/pendulums/pen-{N}.urdf")
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
model = pin.buildModelFromUrdf(fp_urdf)
data = model.createData()
n_samples = q.shape[0]

# set_trace()
u = np.zeros((n_samples, N))
for ii in range(n_samples):
    u[ii,:] = pin.rnea(model, data, q[ii, :], qd[ii, :], qdd[ii, :])

num_rows = 3
num_cols = 2

 # Plot all trajectories (q)
# fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
# axs = axs.flatten()  # Flatten the array of axes for easy iteration
# for ii in range(N):
#     ax = axs[ii]
#     ax.plot(t, q[:, ii], label=f'Integrated Trajectory, q_{ii+1}')
#     ax.legend()
# # Remove empty subplots
# for ax in axs[N:]:
#     fig.delaxes(ax)
# plt.tight_layout()
# plt.savefig("init_guess_q.png")

# export PYTHONPATH="/home/cesarramos/repos/AGHF/ps_aghf/src/ps_aghf":"${PYTHONPATH}"
# export PYTHONPATH="/home/cesarramos/repos/AGHF/ps_aghf/src/":"${PYTHONPATH}"

# Plot all velocities (qd)
# fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
# axs = axs.flatten()  # Flatten the array of axes for easy iteration
# for ii in range(N):
#     ax = axs[ii]
#     idx = ii  # Adjusted index for the second set of trajectories
#     ax.plot(t, qd[:, ii], label=f'Integrated Trajectory qd_{ii+1}')
#     ax.legend()
# # Remove empty subplots
# for ax in axs[N:]:
#     fig.delaxes(ax)
# plt.tight_layout()
# plt.savefig("init_guess_qd.png")

# fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
# axs = axs.flatten()  # Flatten the array of axes for easy iteration
# for ii in range(N):
#     ax = axs[ii]
#     idx = ii  # Adjusted index for the second set of trajectories
#     ax.plot(t, qdd[:, ii], label=f'Integrated Trajectory qdd  _{ii+1}')
#     ax.legend()
# # Remove empty subplots
# for ax in axs[N:]:
#     fig.delaxes(ax)
# plt.tight_layout()

# Plot u at each joint
fig, axs = plt.subplots(num_rows, num_cols, figsize=(20, 6 * num_rows))
axs = axs.flatten()
for ii in range(N):
    ax = axs[ii]
    ax.plot(t, u[:, ii], label=f'u{ii}: Actual/real')
    ax.legend()
for ax in axs[N:]:
    fig.delaxes(ax)
plt.tight_layout()
plt.savefig("deb_scripts/init_guess_u.png")

# plt.plot(t, qdd[:, 1])
plt.show()


# set_trace()