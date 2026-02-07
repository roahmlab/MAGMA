import numpy as np
from scipy.io import loadmat
from scipy.io import savemat
import time
import os
from run_urdf import run_croco
import math
import inspect
from run_urdf import make_dict_storage
from run_urdf import save_to_pickle
import ipdb


FOLDER_STORE = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/expe_pendulum_swingup_small_batch"
FP_DATA = "/home/cesarch/repos/AGHF/AGHF_comparisons/configs/random_config_pendulumns.mat"
URDFS_PATH = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/pendulums"

# debugging debuggingdebuggingdebuggingdebuggingdebugging
NUM_TRIALS = 2
# debugging debuggingdebuggingdebuggingdebuggingdebugging

data_all = loadmat(FP_DATA)

# parameters for crocodyl, comon for all runs
t_final = 2.0
# dt = 1e-2 # WE WILL CHANGE THIS
dt_vec = [1e-4, 1e-3, 1e-2]
weight_x = 1e-2
weight_u = 1e-3
weight_xf = 1e3

n_link_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}

for dt in dt_vec:
    N = math.ceil(t_final / dt)
    for n_links in range(1, 6):

        robot_name = n_link_to_robot_name[n_links]

        for trail_idx in range(1, NUM_TRIALS + 1):
            x0 = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
            x0[0, 0] = -np.pi / 2
            xf = np.zeros(shape=(2 * n_links, 1)).astype(dtype=np.double, order='F')
            xf[0, 0] = np.pi / 2
            X, U, t_solve = run_croco(x0, xf, weight_x=weight_x, weight_u=weight_u, 
                weight_xf=weight_xf, robot_name=robot_name, dt=dt, N=N)
            cost_helper = inspect.getsource(run_croco)
            res = make_dict_storage(x0, xf, weight_x, weight_u, weight_xf, robot_name, dt,
                N, X, U, t_solve, cost_helper)
            res['n_links'] = n_links
            res['trail_idx'] = trail_idx

            # ipdb.set_trace()
            # debugging debuggingdebuggingdebuggingdebuggingdebugging
            fn_store = f"ps-aghf_n-links={n_links}-trail={trail_idx}-dt={dt}.pkl"
            fp_store = os.path.join(FOLDER_STORE, fn_store)
            save_to_pickle(res, fp_store)
            print(f"dt: {dt}, n_links: {n_links}, trail_idx: {trail_idx}")
            # debugging debuggingdebuggingdebuggingdebuggingdebugging