"""
For the 2 link run grid search over random final configurations that are on the
lower half plane.

"""

import multiprocessing as mp
import os
import numpy as np

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.utils import save_to_pickle
from ps_aghf.post_processing import PostProcessing

# Parameters for the real grid search
S_MAX_VEC = [100]
ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
K_VEC = [1e2, 1e3, 5e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9]
P_VEC = [10, 15]
TIMEOUT = 60 * 3 # time in seconds
# Pendulums we will search over
N = 2

# generate random final configuration in the lower half plane
# the velocities will be zero
MIN_POS_DIST = -np.pi / 8
MAX_POS_DIST = np.pi / 8
num_cases = 15
FP_STORE = os.path.join(os.getcwd(), "tuning_scripts/aux_data/lower_half_plane_2p.pkl")

X0_mat = np.zeros(shape=(2*N, num_cases), dtype=np.double, order='F')
X0_mat[0, :] = -np.pi / 2
dist_mat = np.zeros(shape=(2*N, num_cases), dtype=np.double, order='F')
dist_mat[0 : N, :] = np.random.uniform(low=MIN_POS_DIST, high=MAX_POS_DIST, size=(N, num_cases))
Xf_mat = X0_mat + dist_mat

# store the random configurations
data_store = {'X0_mat': X0_mat, 'Xf_mat': Xf_mat}
save_to_pickle(data_store, FP_STORE)


# Folders to store results, they will be created if they don't exist. If they do, the files inside of it will be deleted.
FN_FOLDER = "aug_2p_lower_half_gs"
FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"

PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "grid-search-pendulum-2-links-lower-half-plane"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
MAX_WORKERS = mp.cpu_count() - 6
SET_OBSTACLES = False


# For forward simulation
DT = 1e-2

def main():
    cleanup_folder(FP_FOLDER_STORE)
    all_psets = []
    for ii in range(num_cases):
        X0 = np.reshape(X0_mat[:, ii], newshape=(2*N, 1), order='F')
        Xf = np.reshape(Xf_mat[:, ii], newshape=(2*N, 1), order='F')

        j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
        fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
        curr_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, RUN_NAME,
                                                METHOD_NAME, MAX_STEPS, NS_POINTS, N, j_type, fp_urdf,
                                                X0, Xf, class_cons=ParameterSetBase)
        all_psets = all_psets + curr_psets

    print("number of cases: ", len(all_psets))
    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=MAX_WORKERS)

    # TO POST PROCESS
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)

if __name__ == "__main__":
    main()