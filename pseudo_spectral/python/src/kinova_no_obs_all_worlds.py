"""
In this script we run 100 scenarios for the kinova arm using the PS-AGHF method.
With two set of parameters that look decent from the grid search.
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

FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"
FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kinova_no_obs_all_worlds"
FP_URDF = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
PARAMETER_SETS = [
    {
        'k': 100,
        's_max': 10,
        'N': 5,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,        
    },
    {
        'k': 1_000,
        's_max': 10,
        'N': 7,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,        
    }
]

NB = 7
METHOD_NAME = 'cvode'
MAX_STEPS = int(1e8)
NS_POINTS = int(1e3)
J_TYPE = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')

N_RUNS_PER_SCENARIO = 10

for idx, param_set in enumerate(PARAMETER_SETS):
    k = param_set['k']
    s_max = param_set['s_max']
    N = param_set['N']
    abs_tol = param_set['abs_tol']
    rel_tol = param_set['rel_tol']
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
        ns_points=NS_POINTS,
    )
    