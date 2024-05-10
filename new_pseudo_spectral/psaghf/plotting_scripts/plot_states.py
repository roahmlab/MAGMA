from ps_aghf.plotting import plot_single_state
from ps_aghf.utils import load_from_pickle
from ps_aghf.result import ResultBase
from ps_aghf.aghf import PostAghf

import ipdb
import matplotlib.pyplot as plt
import numpy as np
import os

fn = "name=grid-search-pendulum-1-to-5-LINKS-p=5-s_max=0.0001-k=100.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=0.08040094375610352-fn_urdf=pen-5.urdf.pkl"
fp = os.path.join(os.getcwd(), f"storage/aug_1_5_swingup_gs/{fn}")
result = load_from_pickle(fp) # returns a ResultBase instance
post_aghf = PostAghf(result)
dt = 1e-2
action_functional_vec, vel_dif_vec, accel_dif_vec, norm_ps_values_ds_vec, u_sq_vec, Q_mat, Qd_mat, Qdd_mat, t = post_aghf.compute_ini_fin_quantities(dt, result.sol)

Q_mat_ini = np.squeeze( Q_mat[0, :, :] )
Q_mat_end = np.squeeze( Q_mat[1, :, :] )
N = Q_mat_ini.shape[1]

fig, axs = plt.subplots(N, 1, sharex=True)
plot_single_state(Q_mat_ini, t, axs, label_str="Initial trajectory", data_type="Position")
plot_single_state(Q_mat_end, t, axs, label_str="Final trajectory", data_type="Position")
plt.show()

# ipdb.set_trace()