from ps_aghf.plotting import plot_single_state
from ps_aghf.utils import load_from_pickle
from ps_aghf.result import ResultBase
from ps_aghf.aghf import PostAghf

import ipdb
import matplotlib.pyplot as plt
import numpy as np
import os

# FOLDER_PATH = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_1_5_swingup_state_constraints_gs"
FOLDER_PATH = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs"
FN = 'name=grid-search-kinova-single-world-p=10-s_max=0.0001-k=10000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.36026954650878906-fn_urdf=kinova.urdf.pkl'


# FN = 'name=grid-search-pendulum-1-to-5-LINKS-state-constraint-p=11-s_max=100-k=100000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=18.417543172836304-fn_urdf=pen-5.urdf.pkl'

# fp = os.path.join(os.getcwd(), f"storage/aug_1_5_swingup_gs/{fn}")
fp = os.path.join(FOLDER_PATH, FN)
result = load_from_pickle(fp) # returns a ResultBase instance
post_aghf = PostAghf(result)
dt = 1e-2
action_functional_vec, vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec, Q_mat, Qd_mat, Qdd_mat, t = post_aghf.compute_ini_fin_quantities(dt, result.sol)

Q_mat_ini = np.squeeze( Q_mat[0, :, :] )
Q_mat_end = np.squeeze( Q_mat[1, :, :] )

Qd_mat_ini = np.squeeze( Qd_mat[0, :, :] )
Qd_mat_end = np.squeeze( Qd_mat[1, :, :] )


N = Q_mat_ini.shape[1]

fig, axs = plt.subplots(N, 1, sharex=True)
plot_single_state(Q_mat_ini, t, axs, label_str="Initial trajectory", data_type="Position")
plot_single_state(Q_mat_end, t, axs, label_str="Final trajectory", data_type="Position")

fig, axs = plt.subplots(N, 1, sharex=True)
plot_single_state(Qd_mat_ini, t, axs, label_str="Initial trajectory", data_type="Velocity")
plot_single_state(Qd_mat_end, t, axs, label_str="Final trajectory", data_type="Velocity")

plt.show()

# ipdb.set_trace()

# Store q_traj_ini so can run FK in matlab to visualize the FK of the solution
# Store q_traj_end idem...