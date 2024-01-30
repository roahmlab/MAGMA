"""
In this script we run 100 scenarios for the kinova arm using the PS-AGHF method.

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

# FOLDER_SCENARIOS = "/home/cesarramos/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"
FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds" 
# FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/exp_kino_no_obs" # 1e5
# FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/exp_kino_no_obs_run2" # 1e4
# FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/temp_exp" # experiments
FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/exp_kinova_no_obs_k=1e5_smax10" 

k = 1e5
s_max = 10
N = 4
abs_tol = 1e-10
rel_tol = 1e-10
NB = 7
method_name = 'cvode'
fp_urdf = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
max_steps = 1e8
ns_points = int(1e3)
j_type = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
n_runs_per_scenario = 10
run_all_scenarios(FOLDER_SCENARIOS, k, s_max, N, NB, abs_tol, rel_tol, method_name,
    fp_urdf, j_type, max_steps, n_runs_per_scenario, FOLDER_STORE, ns_points=ns_points)
