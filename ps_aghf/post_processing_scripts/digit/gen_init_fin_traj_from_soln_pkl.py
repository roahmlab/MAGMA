"""
Given a solution pickle we generate the initial and final trajectory
and store it int a .mat file.
"""

import pandas as pd
from ps_aghf.cheb import Cheb
from scipy.io import savemat


fp_in = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_single_step_tune_smax_20/name=grid-search-digit-tune-p=5-s_max=20-k=50000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=7.786191940307617-fn_urdf=digit-v3-modified-pinned.urdf-scenario_idx=None.pkl"
fp_urdf = '/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf'
fp_out = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_single_step_tune_smax_20/name=grid-search-digit-tune-p=5-s_max=20-k=50000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=7.786191940307617-fn_urdf=digit-v3-modified-pinned.urdf-scenario_idx=None_trajectories.mat"

data = pd.read_pickle(fp_in)
N = data.N
cheb = Cheb(p=data.p, N=data.N, X0=data.X0, Xf=data.Xf)

x_traj_ini = cheb.encode(data.sol[0, :])
x_traj_fin = cheb.encode(data.sol[-1, :])

data_mat = {
    "q_traj_ini": x_traj_ini[:, : N],
    "q_traj_fin": x_traj_fin[:, : N],
    "fp_urdf": fp_urdf,
}

savemat(fp_out, data_mat)