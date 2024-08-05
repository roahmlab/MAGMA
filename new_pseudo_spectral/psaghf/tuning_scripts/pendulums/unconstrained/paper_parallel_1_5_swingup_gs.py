import ipdb
import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat
from itertools import product

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/pendulum_saved_worlds" ) )

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
STOPPING_CRITERIA = "u_sq"

# Real run
S_MAX_VEC = [1e-4, 1e-2, 1, 10, 100]
K_VEC = [1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10]
P_VEC = [5, 6, 7, 8, 9, 10, 15, 20]
TIMEOUT = 60 * 3 # time in seconds
MAX_WORKERS = 150 # for a server
MAX_WORKERS_FWD = mp.cpu_count() - 5

# Test run
# S_MAX_VEC = [1]
# K_VEC = [1e5, 1e10]
# P_VEC = [5, 10]
# TIMEOUT = 10 # time in seconds
# MAX_WORKERS = 10
# MAX_WORKERS_FWD = mp.cpu_count() - 5



N_links = [1, 2, 3, 4,  5]
N_to_scenario_name = {ii: f"scenario_pendulum_swingup_n_links={ii}" for ii in range(1, 6)}
N_to_fp_urdf = {ii: os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf") \
                for ii in range(1, 6)}
N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}

########################################################################
FN_FOLDER = "paper_parallel_1_5_swingup"
########################################################################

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


# For forward simulation
DT = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
T_TOTAL = 2.0

# K_CONTROLLER_LIST = [0, 0.1, 1, 10]
K_P_VEC = [0.0, 10, 50, 100, 200]
K_V_VEC = [0.0, 0.1, 10, 50, 100]
K_CONTROLLER_LIST = list( product(K_P_VEC, K_V_VEC) )


FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
FP_FOLDER_PICKLES = FP_FOLDER_INPUT

METHOD_INT = "BDF"
# METHOD_INT = "RK45"

def main():
    cleanup_folder(FP_FOLDER_STORE)
    all_psets = []
    for N in N_links:
        scenario_name = N_to_scenario_name[N]
        fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
        fp_urdf = N_to_fp_urdf[N]
        j_type = N_to_j_type[N]
        data_scenario = loadmat(fp_scenario)
        q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
        q_start = q_traj[0, :].reshape(N, 1)
        q_end = q_traj[-1, :].reshape(N, 1)
        qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
        qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

        curr_psets = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC, abs_tol_v=ABS_TOL_VEC, rel_tol_v=REL_TOL_VEC, 
                                             run_name=RUN_NAME, method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS,
                                             scenario_name=scenario_name, N=N, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj, class_cons=ParameterSetBase)
        
        all_psets += curr_psets
    
    print("number of cases: ", len(all_psets))
    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=int(MAX_WORKERS))   

    print("finished solving in parallel.")

    # TO POST PROCESS part 1
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")

    
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD)
    print("finished forward simulating")    

    print("Finished swingup")

if __name__ == "__main__":
    main()