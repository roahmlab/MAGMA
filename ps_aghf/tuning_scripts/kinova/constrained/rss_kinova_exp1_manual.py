import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat
from itertools import product
import ipdb

from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets

base_dir = os.path.join(os.path.dirname(__file__), "../../../../")
FOLDER_SCENARIOS = os.path.join( base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_constrained_no_obs/" )

# Parameters common to all runs
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-no-obstacles"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)

# For forward simulation
DT = 1e-2
THS = [0.05, 0.1]
T_TOTAL = 2.0
K_P_VEC = [100]
K_V_VEC = [100]
K_CONTROLLER_LIST = list( product(K_P_VEC, K_V_VEC) )
METHOD_INT = "BDF"

# Real run
ABS_TOL_VEC = [1e-10]
REL_TOL_VEC = [1e-10]
STOPPING_CRITERIA = "u_sq"

S_MAX_VEC = [1e-4, 1e-2, 1, 100]
TIME_SCALING_FACTOR_VEC = [1.0]
K_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10]
# P_VEC = [5, 7, 9]
P_VEC = [7]

TIMEOUT = 60 # time in seconds
MAX_WORKERS_SOLVE = 40
MAX_WORKERS_FWD = 40

C_CONS_VEC = [
    # [None, 1, 1, None, None, None],
    [None, 50, 50, None, None, None],
    # [None, 200, 200, None, None, None]
]

K_CONS_VEC = [
    [None, 1e5, 1e5, None, None, None],
    [None, 1e6, 1e6, None, None, None],
    [None, 1e7, 1e7, None, None, None],
    [None, 1e8, 1e8, None, None, None],
    [None, 1e9, 1e9, None, None, None],
    [None, 1e10, 1e10, None, None, None]
]

N = 7
fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
# FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )
N_to_fp_urdf = {N: fp_urdf}

# N_scenarios = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20]
N_scenarios = [1]
N_to_scenario_name = {ii: f"kinova_no_obs_scene_{ii}" for ii in range(1, 21)}

# fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
j_type = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

########################################################################
FN_FOLDER = "paper_parallel_kinova_manual"
########################################################################
MNT_PATH = "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/"

FP_FOLDER_STORE = os.path.join(MNT_PATH, FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
FP_FOLDER_OUTPUT = os.path.join(MNT_PATH, FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"
FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"

# for post processing
FP_FOLDER_INPUT = os.path.join(MNT_PATH, FN_FOLDER)
FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
FP_FOLDER_PICKLES = FP_FOLDER_INPUT

def main():
    # cleanup_folder(FP_FOLDER_STORE)
    # all_psets_ph2 = []

    # for scenario_N in N_scenarios:
    #     scenario_name = N_to_scenario_name[scenario_N]
    #     fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
    #     data_scenario = loadmat(fp_scenario)

    #     q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    #     q_start = q_traj[0, :].reshape(N, 1)
    #     q_end = q_traj[-1, :].reshape(N, 1)
    #     qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(N, 1)
    #     qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(N, 1)
        
    #     q_max = data_scenario['q_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     q_min = data_scenario['q_min'].astype(dtype=np.double, order='F').reshape(-1)
    #     qd_max = data_scenario['qd_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     qd_min = data_scenario['qd_min'].astype(dtype=np.double, order='F').reshape(-1)

    #     x_max = np.concatenate((q_max, qd_max)).astype(dtype=np.double, order='F').reshape(-1)
    #     x_min = np.concatenate((q_min, qd_min)).astype(dtype=np.double, order='F').reshape(-1)

    #     u_max = data_scenario['u_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     u_min = data_scenario['u_min'].astype(dtype=np.double, order='F').reshape(-1)
        
    #     x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    #     xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')

    #     curr_psets_ph2 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC, abs_tol_v=ABS_TOL_VEC, 
    #                                          rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
    #                                          max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
    #                                          N=N, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
    #                                          x_max_lower=x_min,
    #                                          x_max_upper=x_max, 
    #                                          u_max_lower=u_min, 
    #                                          u_max_upper=u_max,
    #                                          u_max_lower_endpoint= -u_max, 
    #                                          u_max_upper_endpoint=u_max, 
    #                                          c_cons_v=C_CONS_VEC, 
    #                                          k_cons_v=K_CONS_VEC, 
    #                                          obs_mat=None,
    #                                          class_cons=ParameterSetActivated,
    #                                          time_scaling_factor_v=TIME_SCALING_FACTOR_VEC,
    #                                          IC_type="straight_line_no_manifold")
        
    #     all_psets_ph2 += curr_psets_ph2
   
    # print("number of cases for phase2: ", len(all_psets_ph2))

    # # ipdb.set_trace()
    
    # experiment = Experiment(parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE)
    # experiment.run_parallel(max_workers=int(MAX_WORKERS_SOLVE), debug=False, skip_ph1=True)
    
    # pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    # _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    # print("finished postprocessing")
    
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating")    

if __name__ == "__main__":
    main()

