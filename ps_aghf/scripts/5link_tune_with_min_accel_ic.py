"""
The goal of this script is to run grid search on the 5link pendulum for p = 5 -> 30
Our hypothesis is that the reason why we cannot solve the 5link is because we have not used
a polynomial of high enough degree.

"""

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest
import copy

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder

import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing


# S_MAX_VEC = [1e-4]
# S_MAX_VEC = [1e-4, 1e-2, 1]
S_MAX_VEC = [100]
ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
K_VEC = [1e2, 5e2, 1e3, 5e3, 1e4, 5e4, 1e5, 5e5, 1e6, 5e6, 1e7, 5e7, 1e8, 5e8, 1e9]
P_VEC = [5, 10, 15, 16, 17, 18, 19, 20, 25,  30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100]
N_LINKS = [5]
FN_FOLDER = "5pend_min_accel"
TIMEOUT = 60 * 30 # time in seconds
SET_OBSTACLES = False
PRINT_DEBUG = False
FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
NS_POINTS = int(1e2)
RUN_NAME = "grid-search-pendulum-5-LINK"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)

FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_FOLDER_OUTPUT = "5_pend_min_accel_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)

FN_TABLE = "result_5_min_accel.csv"
FN_ALL = "result_5_min_accel.pkl"
MAX_WORKERS = 24

# dt to be used when creating the trajectories for all time.
DT = 1e-2

def main():
    cleanup_folder(FP_FOLDER_STORE)
    all_psets = [ ]
    # Generate parameter sets for all the pendulums
    for N in N_LINKS:
        X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
        X0[0] = -np.pi/2
        Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
        Xf[0] = np.pi/2
        j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
        fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
        curr_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, RUN_NAME,
                                             METHOD_NAME, MAX_STEPS, NS_POINTS, N, j_type, fp_urdf,
                                             X0, Xf)
        all_psets = all_psets + curr_psets
    
    # hacky way to update the initial guess using the minimium acceleration guess
    for pset in all_psets:
        pset.init_ps_values = pset.generate_ps_traj_min_accel_v2()

    print("number of cases: ", len(all_psets))
    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=MAX_WORKERS)

    # TO POST PROCESSING
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)

if __name__ == "__main__":
    main()