import os
import multiprocessing as mp
import aligator

from aligator_wrapper.grid_search import GridSearch

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
MAX_WORKERS_SOLVE = 1 # because it seems like crocoddyl is not thread/multiprocess safe
T_TOTAL = 2.0

# Real run
TIMEOUT = 60 * 10
K_CONTROLLER_VEC = [0.0, 0.1, 1.0, 10.0]
WEIGHT_U_VEC = [1e-4, 1e-3, 1e-2]
WEIGHT_X_VEC = [1e-4, 1e-3, 0.0]
WEIGHT_XF_VEC = [1.0, 1e1]

DT_VEC = [1e-3, 1e-4]
# DT_VEC = [1e-4]

TOL_VEC = [1e-2, 1e-3, 1e-6]
MAX_THREADS_ALIGATOR = 1
MU_INIT_ALIGATOR_VEC = [0.01]
MAX_ITERS_ALIGATOR_VEC = [10_000]
VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.QUIET
SCENARIO_NAMES = [f"scenario_{ii}" for ii in range(1, 5)]

# Test run
# TIMEOUT = 60 * 10
# K_CONTROLLER_VEC = [10.0]
# WEIGHT_U_VEC = [1e-4]
# WEIGHT_X_VEC = [1e-4]
# WEIGHT_XF_VEC = [1.0]
# DT_VEC = [1e-3]
# TOL_VEC = [1e-2]
# MAX_THREADS_ALIGATOR = 1
# MU_INIT_ALIGATOR_VEC = [0.01]
# MAX_ITERS_ALIGATOR_VEC = [1000]
# # VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.QUIET
# VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.VERBOSE
# # SCENARIO_NAMES = [f"scenario_{ii}" for ii in range(1, 5)]
# SCENARIO_NAMES = ['scenario_1']

FRAME_NAMES = ['left_toe_roll', 'left_toe_pitch', 'left_tarsus', 'left_knee', 'left_hip_pitch', 
               'left_hip_yaw', 'left_hip_roll', 'left_shoulder_roll', 'left_shoulder_pitch', 
               'left_shoulder_yaw', 'left_elbow', 'right_hip_roll', 'right_hip_yaw', 'right_hip_pitch', 
               'right_knee', 'right_tarsus', 'right_toe_pitch', 'right_toe_roll', 'right_shoulder_roll',
               'right_shoulder_pitch', 'right_shoulder_yaw', 'right_elbow']

###########
FN_FOLDER_STORE = "digit_varying_obstacle"
############

FP_FOLDER_STORE = os.path.abspath( os.path.join( os.getcwd(), "storage", FN_FOLDER_STORE))
ROBOT_NAME = "digit_pinned"
DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"
MAX_WORKERS_FWD = mp.cpu_count() - 5

gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=FP_URDF, timeout=TIMEOUT, max_workers_solve=MAX_WORKERS_SOLVE, 
                scenario_names=SCENARIO_NAMES, k_cont_vec=K_CONTROLLER_VEC, weight_u_vec=WEIGHT_U_VEC, weight_x_vec=WEIGHT_X_VEC, 
                weight_xf_vec=WEIGHT_XF_VEC, dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=FRAME_NAMES, fp_folder_store=FP_FOLDER_STORE, 
                robot_name=ROBOT_NAME, dt_integration=DT_INTEGRATION, ths=THS, max_workers_fwd=MAX_WORKERS_FWD, method_ivp=METHOD_IVP, 
                N=len(FRAME_NAMES), tol_vec=TOL_VEC, mu_init_vec=MU_INIT_ALIGATOR_VEC,max_iters_vec=MAX_ITERS_ALIGATOR_VEC, 
                max_threads_aligator=MAX_THREADS_ALIGATOR, verbose_level_aligator=VERBOSE_LEVEL_ALIGATOR)
print("MAX_WORKERS_SOLVE: ", MAX_WORKERS_SOLVE)

print("Start GS")
gs.run_gs(using_pool=True)

print("Start fwd sim")
gs.run_fwd_sim_all(parallel=True)

print("Start create df")
gs.create_result_df()