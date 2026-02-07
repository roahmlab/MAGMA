# Tune the parameters of the PS-AGHF for the 4link pendulum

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
from itertools import product
from aghf.expe import run_main_from_parameter_sets_swingup_parallel_all

FOLDER_STORE = "/home/cesarramos/repos/AGHF/pseudo_spectral/python/4link_end_grid_search"
URDFS_PATH = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/pendulums/"
FP_URDF = os.path.join(URDFS_PATH, "pen-4.urdf")

## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG
N_vec = [4, 5, 6, 7, 9, 10, 11, 12, 13]
s_max_vec = [1e-2, 1e-1, 1, 5, 10, 15, 20, 50, 100]
k_vec = [1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9]
abs_rel_tol_vec = [(1e-10, 1e-10), (1e-4, 1e-4)]
## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG

## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG
# N_vec = [30]
# s_max_vec = [1000]
# k_vec = [1e5]
# abs_rel_tol_vec = [(1e-4, 1e-4)]
## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG## DEBUG

METHOD_NAME = 'cvode'
MAX_STEPS = 1e8
NS_POINTS = int( 1e3 )
N_LINKS = int(4)
NB = 4
J_TYPE = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

TIMEOUT = 100

MAX_WORKERS = 20

# generate parameter sets
parameter_sets = []
for k, s_max, N, abs_rel_tol in product(k_vec, s_max_vec, N_vec, abs_rel_tol_vec):
    param = {
        'k': k,
        's_max': s_max,
        'N': N,
        'abs_tol': abs_rel_tol[0],
        'rel_tol': abs_rel_tol[0],
        'max_steps': MAX_STEPS,
        'method_name': METHOD_NAME,
        'n_links': N_LINKS,
    }
    parameter_sets.append(param)

n_parameters = len(parameter_sets)

print("number of parameters: ", n_parameters)

ipdb.set_trace()

run_main_from_parameter_sets_swingup_parallel_all(
    max_steps=MAX_STEPS,
    j_type=J_TYPE,
    fp_urdf=FP_URDF,
    timeout=TIMEOUT,
    ns_points=NS_POINTS,
    max_workers=MAX_WORKERS,
    folder_store=FOLDER_STORE,
    NB=NB,
    mini_parameter_sets=parameter_sets,
)