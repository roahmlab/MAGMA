import os
import multiprocessing as mp

from croco_wrapper.grid_search import GridSearch

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )
FP_URDF = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/kinova.urdf")
MAX_WORKERS_SOLVE = mp.cpu_count() - 5 # because it seems like crocoddyl is not thread/multiprocess safe
T_TOTAL = 2.0

K_P_VEC = [0.0, 10, 50, 100, 200]
K_V_VEC = [0.0, 0.1, 10, 50, 100]

# Real run
# WEIGHT_U_VEC = [1e-4, 1e-2, 1e-1]
# WEIGHT_X_VEC = [1e-4, 1e-2, 0.0]
# WEIGHT_XF_VEC = [1e-4, 1, 10]
# DT_VEC = [1e-2, 1e-3, 1e-4]
# WEIGHT_OBS_VEC = [1e-4, 1e-1, 1.0]
# ALPHA_LOG_VEC = [1e-2, 1e-1]
# SCENARIO_NAMES = ["scenario_65"]
# N = 7
# TIMEOUT = 60 * 5

# Test run parallel
WEIGHT_U_VEC = [1e-4, 1e-2, 1e-1]
WEIGHT_X_VEC = [1e-4, 1e-2, 0.0]
WEIGHT_XF_VEC = [1e-4, 1, 10]
DT_VEC = [1e-2, 1e-3, 1e-4]
WEIGHT_OBS_VEC = [1e-4, 1e-1, 1.0]
ALPHA_LOG_VEC = [1e-2, 1e-1]
SCENARIO_NAMES = ["scenario_65"]
N = 7
TIMEOUT = 10

# Test run
# WEIGHT_U_VEC = [1e-4, 1e-2]
# WEIGHT_X_VEC = [1e-4, 1e-2]
# WEIGHT_XF_VEC = [1e-3, 0, 1, 1e3]
# DT_VEC = [1e-2, 1e-3]
# WEIGHT_OBS_VEC = [1e-4]
# ALPHA_LOG_VEC = [1e-2]
# SCENARIO_NAMES = ["scenario_65"]
# N = 7
# TIMEOUT = 60

# weight_u_vec = [1e-4, 1e-2, 1e-1]
# weight_x_vec = [1e-4, 1e-1,0.0]
# weight_xf_vec = [1.0, 1e3]
# weight_obs_vec = [1e-1, 1.0] # weight on the distance to the obstacles
# alpha_log_vec = [1e-2, 1e-1] # a scaling in the log barrieer, log( 1 + (||r||^2) / (\alpha)
# dt_vec = [1e-2, 1e-3]

FRAME_NAMES = [f"joint_{ii}" for ii in range(1, N + 1)]
ROBOT_NAME = "kinova_gen3"
MODE_U = "x0_rnea"
MODE_X = "q_traj"

DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "RK45"
MAX_WORKERS_FWD = mp.cpu_count()

###########
FN_FOLDER_STORE = "paper_seq_scenario_65_obs_kinova"
############
FP_FOLDER_STORE = os.path.abspath( os.path.join( os.getcwd(), "storage", FN_FOLDER_STORE))

gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=FP_URDF, timeout=TIMEOUT, 
                max_workers_solve=MAX_WORKERS_SOLVE, scenario_names=SCENARIO_NAMES,
                k_p_vec=K_P_VEC, k_v_vec=K_V_VEC, weight_u_vec=WEIGHT_U_VEC, weight_x_vec=WEIGHT_X_VEC, 
                weight_xf_vec=WEIGHT_XF_VEC, weight_obs_vec=WEIGHT_OBS_VEC, alpha_log_vec=ALPHA_LOG_VEC, 
                dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=FRAME_NAMES, fp_folder_store=FP_FOLDER_STORE,
                robot_name=ROBOT_NAME, dt_integration=DT_INTEGRATION, ths=THS, max_workers_fwd=MAX_WORKERS_FWD,
                method_ivp=METHOD_IVP, N=len(FRAME_NAMES), mode_u=MODE_U, mode_x=MODE_X)

print("MAX_WORKERS_SOLVE: ", MAX_WORKERS_SOLVE)

# print("Start GS")
# gs.run_gs()

print("Start fwd sim")
gs.run_fwd_sim_all(K_P_VEC, K_V_VEC, parallel=True)

print("Start create df")
gs.create_result_df()