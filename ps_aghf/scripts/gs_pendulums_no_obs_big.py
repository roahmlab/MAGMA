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

# This values are to sanity check against the csv from before.
S_MAX_VEC = [100]
ABS_TOL_VEC = [1e-10]
REL_TOL_VEC = [1e-10]
K_VEC = [1e2, 1e3, 1e4, 1e5, 1e6, 1e7]
N_LINKS = [1, 2, 3, 4, 5]
P_VEC = [4, 5, 6, 7, 8, 9, 10, 11]
FN_FOLDER = "1_5_pend_gs_BIG"
TIMEOUT = 60 * 30 # time in seconds
# TIMEOUT = 45
SET_OBSTACLES = False
PRINT_DEBUG = False
FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
# make FP_FOLDER_STORE an absolute path
# ABS_FP_FOLDER_STORE = os.path.abspath(FP_FOLDER_STORE)
# ipdb.set_trace()
NS_POINTS = int(1e2)
RUN_NAME = "grid-search-pendulums"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)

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
    print("number of cases: ", len(all_psets))
    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=24)

if __name__ == "__main__":
    main()