import numpy as np
import os

from croco_wrapper.grid_search import GridSearch
import multiprocessing as mp

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
MAX_WORKERS_SOLVE = 40
MAX_WORKERS_FWD = mp.cpu_count()
FRAME_NAMES = ['left_toe_roll', 'left_toe_pitch', 'left_tarsus', 'left_knee', 'left_hip_pitch', 
               'left_hip_yaw', 'left_hip_roll', 'left_shoulder_roll', 'left_shoulder_pitch', 
               'left_shoulder_yaw', 'left_elbow', 'right_hip_roll', 'right_hip_yaw', 'right_hip_pitch',     
               'right_knee', 'right_tarsus', 'right_toe_pitch', 'right_toe_roll', 'right_shoulder_roll',
               'right_shoulder_pitch', 'right_shoulder_yaw', 'right_elbow']
T_TOTAL = 2.0
ROBOT_NAME = "digit_pinned"
DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"


# Real run
TIMEOUT = 60 * 5
WEIGHT_U_VEC = [1e-4, 1e-3, 1e-2, 1e-1]
WEIGHT_X_VEC = [1e-4, 1e-3, 1e-2, 1e-1, 0.0, 1, 1e1]
WEIGHT_XF_VEC = [1e-4, 1.0, 10, 1e3]
DT_VEC = [1e-2, 1e-3, 1e-4]
WEIGHT_OBS_VEC = [1e-4, 1e-1, 1.0]
ALPHA_LOG_VEC = [1e-2, 1e-1]
SCENARIO_NAMES = [f"scenario_{ii}" for ii in range(2, 12, 2)]
MODE_INIT_GUESS_LIST = ["zeros", "line_and_rnea", "x0_rnea"]
K_P_VEC = [10, 100]
K_V_VEC = [10, 100]

# Test run
# TIMEOUT = 15
# WEIGHT_U_VEC = [1e-4]
# WEIGHT_X_VEC = [1e-4]
# WEIGHT_XF_VEC = [1e3]
# DT_VEC = [1e-2]
# WEIGHT_OBS_VEC = [1e-4]
# ALPHA_LOG_VEC = [1e-2]
# SCENARIO_NAMES = ["scenario_1"]
# MODE_INIT_GUESS_LIST = ["zeros"]
# K_P_VEC = [100]
# K_V_VEC = [50]

#######
FN_FOLDER_STORE = "paper_parallel_digit_step_scenario_2_11_obstacles"
#######

for mode_init_guess in MODE_INIT_GUESS_LIST:
    fp_folder_store = os.path.abspath( os.path.join( os.getcwd(), "storage", FN_FOLDER_STORE + f"_{mode_init_guess}"))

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

