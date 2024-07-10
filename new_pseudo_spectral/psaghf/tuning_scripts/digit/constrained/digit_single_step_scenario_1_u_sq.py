"""
Given scenario_1.mat for digit we tune search over parameters and select the parameter  based on the best
acceleration difference.
"""

import ipdb
import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere


ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]

# Parameters for the test grid search
# S_MAX_VEC = [1, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]
# K_VEC = [1e2, 5e2, 1e3, 5e3, 1e4, 5e4, 1e5, 5e5, 1e6, 5e6, 1e7, 5e7, 1e8, 5e8, 1e9]
# P_VEC = [5]
# TIMEOUT = 60 * 5 # time in seconds
# C_CONS_VEC = [1, 50,  200]
# K_CONS_VEC = [1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9]

# for a test run
S_MAX_VEC = [1e-4, 1e-3, 1e-2, 1e-1, 1, 10]
K_VEC = [1e5, 1e8]
P_VEC = [5]
TIMEOUT = 60 * 5 # time in seconds
C_CONS_VEC = [200]
K_CONS_VEC = [1e7]

FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf" ) )
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

##########################
FN_FOLDER = "digit_scenario_1_tune_u_sq"
##########################

FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"
FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
# for post processing
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)

# Parameters common to all runs
SET_OBSTACLES = True # this will be deprecated soon
PRINT_DEBUG = False
NS_POINTS = int(50)
RUN_NAME = "grid-search-over-obstacle-digit-tune"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
# MAX_WORKERS = mp.cpu_count() - 2 # for my laptop
MAX_WORKERS = mp.cpu_count() - 30 # for a server

N = 22 # number of bodies
J_TYPE = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

# For forward simulation
DT = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
T_TOTAL = 2.0
K_CONTROLLER_LIST = [0, 0.1, 1, 10]
FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
N_to_fp_urdf = {22: FP_URDF}
FP_FOLDER_PICKLES = FP_FOLDER_INPUT

# STOPPING_CRITERIA = "acc_diff"
STOPPING_CRITERIA = "u_sq"

SCENARIO_IDX = 1
FP_SCENARIO_IDX = os.path.join(FOLDER_SCENARIOS, f"scenario_{SCENARIO_IDX}.mat")

def main():
    cleanup_folder(FP_FOLDER_STORE)
    data_scenario = loadmat(FP_SCENARIO_IDX)
    obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T 
    q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    q_start = q_traj[0, :].reshape(N, 1)
    q_end = q_traj[-1, :].reshape(N, 1)
    qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
    qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

    x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

    all_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, RUN_NAME,
                                        METHOD_NAME, MAX_STEPS, NS_POINTS, N, J_TYPE, FP_URDF,
                                        x0, xf, class_cons=ParameterSetActivatedSimpleSphere, c_cons_v=C_CONS_VEC,
                                        k_cons_v=K_CONS_VEC, obs_mat=obs_mat, scenario_idx=SCENARIO_IDX, q_traj=q_traj)

    print("number of cases: ", len(all_psets))

    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=MAX_WORKERS)

    # TO POST PROCESS part 1
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT, stopping_criteria=STOPPING_CRITERIA)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)
    print("finished postprocessing")

    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS)
    pp_fwd.run(MAX_WORKERS)
    print("finished forward simulating")

if __name__ == "__main__":
    main()