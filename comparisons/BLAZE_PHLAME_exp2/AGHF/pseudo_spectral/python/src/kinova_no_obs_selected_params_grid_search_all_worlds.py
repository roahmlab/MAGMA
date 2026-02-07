"""
Iterate through all the worlds.
    For each run grid search and store results
"""
from scipy.io import loadmat
import numpy as np
import ipdb
import os
from pebble import ProcessPool
from concurrent.futures import TimeoutError
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import time
import ipdb
import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from utils.cheb import get_resultant_trajectory
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
# import aghf_pybind
from datetime import datetime
from itertools import product
import pickle
import os
import concurrent.futures
from aghf.pde import interpolate_matrix
import aghf.aghf_pybind as aghf_pybind
from aghf.pde import right_hand_side_scikits
from aghf.expe import run_all_scenarios


FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kinova_no_obs_grid_search_selected_set_all_worlds"
FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"

PARAM_SET = [
    {
        'N': 7,
        'k': 100,
        's_max': 10,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },
    {
        'N': 7,
        'k': 1000,
        's_max': 10,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },
    {
        'N': 7,
        'k': 10_000,
        's_max': 100,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },
    {
        'N': 11,
        'k': 100,
        's_max': 0.1,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },
    {
        'N': 5,
        'k': 100,
        's_max': 10,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },
    {
        'N': 5,
        'k': 1000,
        's_max': 10,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },
    {
        'N': 5,
        'k': 10_000,
        's_max': 100,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
    },        
]
METHOD_NAME = 'cvode'
NS_POINTS = 100
N_RUNS_PER_SCENARIO = 1
FP_URDF = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
MAX_STEPS = 1e8 # for cvode
NB = 7
J_TYPE = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

for ii, param in enumerate(PARAM_SET):
    k = param['k']
    s_max = param['s_max']
    N = param['N']
    abs_tol = param['abs_tol']
    rel_tol = param['rel_tol']
    method_name = METHOD_NAME

    run_all_scenarios(
        folder_scenarios=FOLDER_SCENARIOS,
        k=k, 
        s_max=s_max, 
        N=N, 
        NB=NB, 
        abs_tol=abs_tol, 
        rel_tol=rel_tol,
        method_name=METHOD_NAME,
        fp_urdf=FP_URDF,
        j_type=J_TYPE,
        max_steps=MAX_STEPS,
        n_runs=N_RUNS_PER_SCENARIO,
        folder_store=FOLDER_STORE,
        ns_points=NS_POINTS
    )