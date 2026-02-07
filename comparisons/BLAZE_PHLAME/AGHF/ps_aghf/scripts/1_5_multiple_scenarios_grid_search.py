import os
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.utils import load_from_pickle
from ps_aghf.post_processing import PostProcessing
from ps_aghf.parameter_set import generate_parameter_sets

FP_DATA = os.path.join(os.getcwd(), "storage/", "data_all_pendulum_easy_hard", "pendulum_ic_easy_hard.pkl")
data = load_from_pickle(FP_DATA)
# keys 1, 2, 3, 4, 5; first element is X0_mat, second Xf_mat

FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", "data_1_LINK_multiple_scenarios")
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", "data_1_LINK_multiple_scenarios_csv")
FN_TABLE = "result_1_LINK_multiple_scenarios.csv"
FN_ALL = "result_1_LINK_multiple_scenarios_all.pkl"

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
NS_POINTS = int(50)
# S_MAX_VEC = [10.0]
S_MAX_VEC = [100]
K_VEC = [1e2, 5e2, 1e3, 5e3, 1e4, 5e4, 1e5, 5e5, 1e6]
P_VEC = [5, 10, 15, 16, 17, 18, 19, 20, 25,  30, 35, 40]
# IC_TYPE_VEC = [None, "low_acc"]
IC_TYPE_VEC = ["low_acc"]
# N_LINKS_VEC = [1, 2, 3, 4, 5]
N_LINKS_VEC = [1]
MAX_WORKERS = 24
TIMEOUT = 60*30
SET_OBSTACLES = False
PRINT_DEBUG = False

# main
all_psets = []
for N in N_LINKS_VEC:
    X0_mat = data[N][0]
    Xf_mat = data[N][1]
    for ii in range(X0_mat.shape[1]):
        for ic_type in IC_TYPE_VEC:
            X0 = X0_mat[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')
            Xf = Xf_mat[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F')
            run_name = f"pendulum-{N}-LINK-ic-{ic_type}-trial-{ii}"
            j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
            fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
            curr_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, run_name,
                                             METHOD_NAME, MAX_STEPS, NS_POINTS, N, j_type, fp_urdf,
                                             X0, Xf, IC_type=ic_type)
            all_psets = all_psets + curr_psets

print("number of cases: ", len(all_psets))

cleanup_folder(FP_FOLDER_STORE)
experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
experiment.run_parallel(max_workers=MAX_WORKERS)

pp = PostProcessing(FP_FOLDER_STORE, FP_FOLDER_OUTPUT, dt=1e-2)
_ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)

"""
We are missing the code to forward simulate the solution and compare
the absolute difference of the final integreated state versus
the boundary condition.

Also, we need to add the code to add u_sq after the forward simulation.
"""