import os
import multiprocessing as mp
import aligator

from aligator_wrapper.grid_search import GridSearch

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )

MAX_WORKERS_SOLVE = 1 # because it seems like crocoddyl is not thread/multiprocess safe
T_TOTAL = 2.0

# Real run
# K_CONTROLLER_VEC = [0.0, 0.1, 1.0, 10.0]
K_P_VEC = [0.0, 10, 50, 100, 200]
K_V_VEC = [0.0, 0.1, 10, 50, 100]

# Real run
# TIMEOUT = 60 * 5
# WEIGHT_U_VEC = [1e-4, 1e-3, 1e-2]
# WEIGHT_X_VEC = [1e-4, 1e-3, 0.0]
# WEIGHT_XF_VEC = [1e-6, 1.0, 1e1]
# DT_VEC = [1e-2, 1e-3, 1e-4]
# TOL_VEC = [1e-2, 1e-3, 1e-6]
# MU_INIT_ALIGATOR_VEC = [0.01]
# MAX_ITERS_ALIGATOR_VEC = [100_000]
# MAX_THREADS_ALIGATOR = 1
# VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.QUIET

# Test run
TIMEOUT = 60*5
WEIGHT_U_VEC = [1e-4]
WEIGHT_X_VEC = [1]
WEIGHT_XF_VEC = [1e-1]
DT_VEC = [1e-2]
# TOL_VEC = [1e-6]
TOL_VEC = [1e-2]
MU_INIT_ALIGATOR_VEC = [1e-7]
MAX_ITERS_ALIGATOR_VEC = [500]
MAX_THREADS_ALIGATOR = 1
VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.VERBOSE

SCENARIO_NAMES = ["scenario_65"]

N = 7
FRAME_NAMES = [f"joint_{ii}" for ii in range(1, 8)]

###########
FN_FOLDER_STORE = "paper_kinova_sc_65_obs"
############


FP_FOLDER_STORE = os.path.abspath( os.path.join( os.getcwd(), "storage", FN_FOLDER_STORE))
ROBOT_NAME = "kinova_gen3"
DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"
MAX_WORKERS_FWD = mp.cpu_count() - 5

gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=FP_URDF, timeout=TIMEOUT, max_workers_solve=MAX_WORKERS_SOLVE, 
                scenario_names=SCENARIO_NAMES, k_p_vec=K_P_VEC, k_v_vec=K_V_VEC, weight_u_vec=WEIGHT_U_VEC, weight_x_vec=WEIGHT_X_VEC, 
                weight_xf_vec=WEIGHT_XF_VEC, dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=FRAME_NAMES, fp_folder_store=FP_FOLDER_STORE, 
                robot_name=ROBOT_NAME, dt_integration=DT_INTEGRATION, ths=THS, max_workers_fwd=MAX_WORKERS_FWD, method_ivp=METHOD_IVP, 
                N=len(FRAME_NAMES), tol_vec=TOL_VEC, mu_init_vec=MU_INIT_ALIGATOR_VEC,max_iters_vec=MAX_ITERS_ALIGATOR_VEC, 
                max_threads_aligator=MAX_THREADS_ALIGATOR, verbose_level_aligator=VERBOSE_LEVEL_ALIGATOR)
print("MAX_WORKERS_SOLVE: ", MAX_WORKERS_SOLVE)

print("Start GS")
gs.run_gs(using_pool=True)

print("Start fwd sim")
gs.run_fwd_sim_all(K_P_VEC, K_V_VEC, parallel=True)

print("Start create df")
gs.create_result_df()