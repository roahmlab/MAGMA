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

NUM_TRIALS = 100

data_all = loadmat(FP_DATA)

# general parameters
NS_POINTS = int( 1e3 )

# parameters for aghf
parameter_sets = [
    {
        'k': 10_000,
        's_max': 100,
        'N': 5,
        'abs_tol': 1e-4,
        'rel_tol': 1e-4,
        'max_steps': 1e8,
        'method_name': 'cvode',
        'set_name': 'one',
    },
]


for param_set in parameter_sets:
    n_links = 4

    fp_urdf = URDFS_PATH + 'pen-' + str(n_links) + '.urdf'

    for trail_idx in range(1, NUM_TRIALS + 1):
        x0 = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
        x0[0, 0] = -np.pi / 2
        xf = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
        xf[0, 0] = np.pi / 2

        # Obtain parameters for this run
        k = param_set['k']
        s_max = param_set['s_max']
        N = param_set['N']
        abs_tol = param_set['abs_tol']
        rel_tol = param_set['rel_tol']
        max_steps = param_set['max_steps']
        method_name = param_set['method_name']
        set_name = param_set['set_name']


        # the following code should be reogranize somewhere else
        chebnodes, D, D2 = get_chebnodes_Ds(N)
        old_aps, old_aps_stacked = generate_line_ic(N, n_links, x0, xf, D)

        data = [
            [1.5708, 0, 0, 0, -0.0000, -0.0000, -0.0000, -0.0000],
            [1.5472, 0.0491, 0.0491, 0.0491, 0.3516, -0.4602, -0.4602, -0.4602],
            [0.8539, 0.3368, 0.3368, 0.3368, 2.4096, -0.4602, -0.4602, -0.4602],
            [-0.8539, 0.3368, 0.3368, 0.3368, 2.4096, 0.4602, 0.4602, 0.4602],
            [-1.5472, 0.0491, 0.0491, 0.0491, 0.3516, 0.4602, 0.4602, 0.4602],
            [-1.5708, 0, 0, 0, -0.0000, 0, 0, 0]
        ]
        # Convert to NumPy array
        aps_stacked = np.array(data)
        aps = aps_stacked[ 1 : -1, :].T.flatten()
        aps = aps.astype(dtype=np.double, order='F')
        ipdb.set_trace()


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
        res['set_name'] = set_name
        print(f"n_links: {n_links}, t_solve: {res['t_solve']}, set_name: {set_name}")
        ipdb.set_trace()
        # fn_store = f"ps-aghf_n-links={n_links}-trail={trail_idx}-set_name={set_name}.pkl" # ADD PARAMETER SET NAME
        # fp_store = os.path.join(FOLDER_STORE, fn_store)
        # save_to_pickle(res, fp_store)