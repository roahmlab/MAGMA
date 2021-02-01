import numpy as np
from scipy.io import loadmat
from scipy.io import savemat
import time
from aghf.expe import run_kinova_NMT_barr_single
from utils.cheb import get_chebnodes_Ds
from aghf.pde import generate_line_ic
from utils.extra import save_to_pickle
import os
import ipdb


FP_DATA = "/home/cesarch/repos/AGHF/AGHF_comparisons/configs/random_config_pendulumns.mat"
FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/pendulum_swingup_storage"
URDFS_PATH = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/pendulums/"

# WHILE DEBUGGING!!!!!!!!!!!!!!!!
NUM_TRIALS = 1

data_all = loadmat(FP_DATA)

# general parameters
NS_POINTS = int( 1e3 )

# parameters for aghf
k = 10000
s_max = 10
N = 5
abs_tol = 1e-10
rel_tol = 1e-10
max_steps = 1e8
method_name = 'cvode'


# debugging
for n_links in range(1, 6):
    fp_urdf = URDFS_PATH + 'pen-' + str(n_links) + '.urdf'

    for trail_idx in range(1, NUM_TRIALS + 1):
        x0 = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
        x0[0, 0] = -np.pi / 2
        xf = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
        xf[0, 0] = np.pi / 2

        # the following code should be reogranize somewhere else
        chebnodes, D, D2 = get_chebnodes_Ds(N)
        aps, aps_stacked = generate_line_ic(N, n_links, x0, xf, D)
        j_type = (3 * np.ones(shape=(n_links, 1))).astype(dtype=np.double, order='F')

        res = run_kinova_NMT_barr_single(
            aps=aps,
            x0=x0,
            xf=xf,
            N=N,
            s_max=s_max,
            k=k,
            abs_tol=abs_tol, 
            rel_tol=rel_tol,
            method_name=method_name,
            NB=n_links,
            fp_urdf=fp_urdf,
            j_type=j_type,
            max_steps=max_steps,
            ns_points=NS_POINTS,
        )
        res['n_links'] = n_links
        res['trail_idx'] = trail_idx
        print(f"n_links: {n_links}, t_solve: {res['t_solve']}")

        # while debugging!!!!!!!!!!!!!!!!!
        # fn_store = f"ps-aghf_n-links={n_links}-trail={trail_idx}.pkl"
        # fp_store = os.path.join(FOLDER_STORE, fn_store)
        # save_to_pickle(res, fp_store)