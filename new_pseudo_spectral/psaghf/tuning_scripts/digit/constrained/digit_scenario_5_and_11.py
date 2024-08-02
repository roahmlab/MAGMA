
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
# S_MAX_VEC = [1e-4, 1e-2, 1, 5, 10]
# K_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11]
# P_VEC = [5]
# TIMEOUT = 60 * 1 # time in seconds
# C_CONS_VEC = [1e-2, 1, 25, 100, 200]
# K_CONS_VEC = [1e7, 1e8, 1e9, 1e10]

S_MAX_VEC = [1e-4, 1e-2, 1, 5, 10, 50, 100, 150, 200]
K_VEC = [1e9]
P_VEC = [5]
TIMEOUT = 60 * 1 # time in seconds
C_CONS_VEC = [1e-2, 1, 25, 100, 200]
K_CONS_VEC = [1e9]


# SCENARIOS_NAME_IDX = [("scenario_5.mat", 5), ("scenario_11.mat", 11)]
SCENARIOS_NAME_IDX = [("scenario_11", 11)]

# NOTE: test run
# S_MAX_VEC = [1e-4, 1e-3, 1e-2, 1e-1, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
# K_VEC = [10000000.0]
# P_VEC = [5]
# TIMEOUT = 60 * 1 # time in seconds
# C_CONS_VEC = [1, 50, 200]
# K_CONS_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10]
# SCENARIOS_NAME_IDX = [("scenario_5.mat", 5)  ]

FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

##############################
FN_FOLDER = "digit_scenario_5_and_11_tune_finer"
##############################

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

MAX_WORKERS_SOLVE = 20 # for a server
MAX_WORKERS_FWD = mp.cpu_count()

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
METHOD_INT = 'BDF'

# STOPPING_CRITERIA = "acc_diff"
STOPPING_CRITERIA = "u_sq"
# SCENARIO_NAMES = [f"scenario_{ii}.mat" for ii in range(1, 12)]

def main():
    cleanup_folder(FP_FOLDER_STORE)
    all_psets = []
    for scenario_name, scenario_index in SCENARIOS_NAME_IDX:
        fp_scenario_idx = os.path.join(FOLDER_SCENARIOS, scenario_name)
        data_scenario = loadmat(fp_scenario_idx)
        obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T 
        q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
        q_start = q_traj[0, :].reshape(N, 1)
        q_end = q_traj[-1, :].reshape(N, 1)
        qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
        qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
    
        curr_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, RUN_NAME,
                                                METHOD_NAME, MAX_STEPS, NS_POINTS, N, J_TYPE, FP_URDF,
                                                x0, xf, class_cons=ParameterSetActivatedSimpleSphere, c_cons_v=C_CONS_VEC,
                                                k_cons_v=K_CONS_VEC, obs_mat=obs_mat, scenario_name=scenario_name, q_traj=q_traj)
        
        all_psets += curr_psets
    
    print("number of cases: ", len(all_psets))
    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=int(MAX_WORKERS_SOLVE))   

    print("finished solving in parallel.")

    # TO POST PROCESS part 1
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")

    
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating")

if __name__ == "__main__":
    main()    