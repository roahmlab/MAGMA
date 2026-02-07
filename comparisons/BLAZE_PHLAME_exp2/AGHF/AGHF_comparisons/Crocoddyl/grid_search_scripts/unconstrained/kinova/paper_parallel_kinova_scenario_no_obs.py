import os
import multiprocessing as mp

from croco_wrapper.grid_search import GridSearch

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/kinova.urdf")
MAX_WORKERS_SOLVE = mp.cpu_count()
# MAX_WORKERS_SOLVE = 150
T_TOTAL = 2.0
N = 7
FRAME_NAMES = [f"joint_{ii}" for ii in range(1, N + 1)]
ROBOT_NAME = "kinova_gen3"
DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"
MAX_WORKERS_FWD = mp.cpu_count()

# Real run
TIMEOUT = 60 * 5
WEIGHT_U_VEC = [1e-4, 1e-3, 1e-2, 1e-1]
WEIGHT_X_VEC = [1e-4, 1e-3, 1e-2, 1e-1, 0.0, 1, 1e1]
WEIGHT_XF_VEC = [1e-4, 1.0, 10, 1e3]
DT_VEC = [1e-2, 1e-3, 1e-4]
SCENARIO_NAMES = ["scenario_12_no_obs", "scenario_13_no_obs", "scenario_22_no_obs", "scenario_48_no_obs", "scenario_65_no_obs"]
WEIGHT_OBS_VEC = [None]
ALPHA_LOG_VEC = [None]
MODE_INIT_GUESS_LIST = ["zeros", "line_and_rnea", "x0_rnea"]
K_P_VEC = [10, 100]
K_V_VEC = [10, 100]

# Test run
# TIMEOUT = 15
# WEIGHT_U_VEC = [1e-4]
# WEIGHT_X_VEC = [1e-4]
# WEIGHT_XF_VEC = [1]
# DT_VEC = [1e-2]
# WEIGHT_OBS_VEC = [None]
# ALPHA_LOG_VEC = [None]
# SCENARIO_NAMES = ["scenario_13_no_obs"]
# MODE_INIT_GUESS_LIST = ["zeros"]
# K_P_VEC = [100]
# K_V_VEC = [50]


###########
FN_FOLDER_STORE = "paper_parallel_scenario_no_obs_kinova"
############

for mode_init_guess in MODE_INIT_GUESS_LIST:
    
    fp_folder_store = os.path.abspath( os.path.join( os.getcwd(), "storage", FN_FOLDER_STORE + f"_{mode_init_guess}"))
    print("fp_folder_store: ", fp_folder_store)

    gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=FP_URDF, timeout=TIMEOUT, 
                    max_workers_solve=MAX_WORKERS_SOLVE, scenario_names=SCENARIO_NAMES,
                    k_p_vec=K_P_VEC, k_v_vec=K_V_VEC, weight_u_vec=WEIGHT_U_VEC, weight_x_vec=WEIGHT_X_VEC, 
                    weight_xf_vec=WEIGHT_XF_VEC, weight_obs_vec=WEIGHT_OBS_VEC, alpha_log_vec=ALPHA_LOG_VEC, 
                    dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=FRAME_NAMES, fp_folder_store=fp_folder_store,
                    robot_name=ROBOT_NAME, dt_integration=DT_INTEGRATION, ths=THS, max_workers_fwd=MAX_WORKERS_FWD,
                    method_ivp=METHOD_IVP, N=len(FRAME_NAMES), mode_init_guess=mode_init_guess)

    print("MAX_WORKERS_SOLVE: ", MAX_WORKERS_SOLVE)

    print("Start GS")
    gs.run_gs()

    print("Start fwd sim")
    gs.run_fwd_sim_all(K_P_VEC, K_V_VEC, parallel=True)

    print("Start create df")
    gs.create_result_df()