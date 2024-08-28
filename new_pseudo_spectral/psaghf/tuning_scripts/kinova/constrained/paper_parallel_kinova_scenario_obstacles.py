import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat
from itertools import product
import ipdb

from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
N = 7

# Parameters common to all runs
SET_OBSTACLES = True # this will be deprecated soon
PRINT_DEBUG = False
NS_POINTS = int(50)
RUN_NAME = "kinova-scenario-65-obs"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)

# For forward simulation
DT = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
T_TOTAL = 2.0
K_P_VEC = [10, 100]
K_V_VEC = [10, 100]
K_CONTROLLER_LIST = list( product(K_P_VEC, K_V_VEC) )
METHOD_INT = "BDF"

# Real run
ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
STOPPING_CRITERIA = "u_sq"
S_MAX_VEC = [1e-4, 1e-2, 1e-1, 1, 5, 10, 25, 50, 100]
K_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10]
P_VEC = [5, 6, 7, 8, 9, 10, 15]
C_CONS_VEC = [1, 50, 200]
K_CONS_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10]
TIMEOUT = 60 * 5 # time in seconds
MAX_WORKERS_SOLVE = mp.cpu_count()
MAX_WORKERS_FWD = mp.cpu_count()

# Test run
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC = [1e-4, 1]
# K_VEC = [1e8]
# P_VEC = [5, 6]
# C_CONS_VEC = [1]
# K_CONS_VEC = [1e5]
# TIMEOUT = 60 * 5 # time in seconds
# MAX_WORKERS_SOLVE = mp.cpu_count()
# MAX_WORKERS_FWD = mp.cpu_count()


FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )
# SCENARIO_NAMES = ["scenario_65"]
# SCENARIO_NAMES = ["scenario_12", "scenario_13", "scenario_22", "scenario_48", "scenario_65"]
SCENARIO_NAMES = ["scenario_12", "scenario_13", "scenario_22", "scenario_48"]


J_TYPE = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
N_to_fp_urdf = {N: FP_URDF}



def main():
    for scenario_name in SCENARIO_NAMES:

        ############################################################################
        FN_FOLDER = f"paper_parallel_kinova_{scenario_name}_obs"
        ############################################################################
        FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
        FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
        FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)
        FN_TABLE = "result_" + FN_FOLDER + ".csv"
        FN_ALL = "result_" + FN_FOLDER + "_all.csv"
        FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
        # for post processing
        FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)

        FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
        FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
        FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
        FP_FOLDER_PICKLES = FP_FOLDER_INPUT        
        
        cleanup_folder(FP_FOLDER_STORE)

        fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
        data_scenario = loadmat(fp_scenario)
        obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T 
        q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
        q_start = q_traj[0, :].reshape(N, 1)
        q_end = q_traj[-1, :].reshape(N, 1)
        qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
        qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)

        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

        all_psets = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC, abs_tol_v=ABS_TOL_VEC, rel_tol_v=REL_TOL_VEC, 
                                             run_name=RUN_NAME, method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS,
                                             scenario_name=scenario_name, N=N, j_type=J_TYPE, fp_urdf=FP_URDF, X0=x0, Xf=xf, 
                                             q_traj=q_traj, class_cons=ParameterSetActivatedSimpleSphere, c_cons_v=C_CONS_VEC,
                                             k_cons_v=K_CONS_VEC, obs_mat=obs_mat,)


        print("number of cases: ", len(all_psets))
        experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
        experiment.run_parallel( max_workers=int(MAX_WORKERS_SOLVE) )

        print("finished solving in parallel.")

        # TO POST PROCESS part 1
        pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
        _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
        print("finished postprocessing")

        pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                        fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS, method_int=METHOD_INT)
        pp_fwd.run(MAX_WORKERS_FWD)
        print("finished forward simulating")

        print("Finished kinova scenario: ", scenario_name)

if __name__ == "__main__":
    main()