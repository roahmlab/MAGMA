import os
import multiprocessing as mp
import numpy as np
from croco_wrapper.grid_search import GridSearch

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/pendulum_saved_worlds" ) )

N_to_scenario_name = {ii: f"scenario_pendulum_swingup_n_links={ii}" for ii in range(1, 6)}
N_to_fp_urdf = {ii: os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf") \
                for ii in range(1, 6)}
N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}
N_to_frame_names = {ii: [f"joint_{jj}" for jj in range(1, ii + 1)] for ii in range(1, 6)}
N_to_folder_store = {ii: f"paper_seq_pendulum_links_{ii}" for ii in range(1, 6)}
N_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}

MAX_WORKERS_SOLVE = 1 # because it seems like crocoddyl is not thread/multiprocess safe
T_TOTAL = 2.0


# K_CONTROLLER_VEC = [0.0, 0.1, 1.0, 10.0]
K_P_VEC = [0.0, 10, 50, 100, 200]
K_V_VEC = [0.0, 0.1, 10, 50, 100]

# Real run
# WEIGHT_U_VEC = [1e-4, 1e-3, 1e-2]
# WEIGHT_X_VEC = [1e-4, 1e-2, 0.0, 1]
# WEIGHT_XF_VEC = [1e-4, 1.0, 10]
# DT_VEC = [1e-2, 1e-3, 1e-4]
# WEIGHT_OBS_VEC = [None]
# ALPHA_LOG_VEC = [None]
# TIMEOUT = 60 * 3

# Test run
WEIGHT_U_VEC = [1e-4]
WEIGHT_X_VEC = [1e-4]
WEIGHT_XF_VEC = [1e-4]
DT_VEC = [1e-2, 1e-4]
WEIGHT_OBS_VEC = [None]
ALPHA_LOG_VEC = [None]
TIMEOUT = 15

DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"
# METHOD_IVP = "RK45"
MAX_WORKERS_FWD = mp.cpu_count()

N_links = [1, 2, 3, 4, 5]


for N in N_links:
    fp_urdf = N_to_fp_urdf[N]
    scenario_name = N_to_scenario_name[N]
    j_type = N_to_j_type[N]
    frame_names = N_to_frame_names[N]
    fn_folder_store = N_to_folder_store[N]
    robot_name = N_to_robot_name[N]
    fp_folder_store = os.path.abspath( os.path.join( os.getcwd(), "storage", fn_folder_store))
    print("fp_folder_store: ", fp_folder_store)
    gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=fp_urdf, timeout=TIMEOUT, max_workers_solve=MAX_WORKERS_SOLVE, 
                    scenario_names=[scenario_name], k_p_vec=K_P_VEC, k_v_vec=K_V_VEC, weight_u_vec=WEIGHT_U_VEC, 
                    weight_x_vec=WEIGHT_X_VEC, weight_xf_vec=WEIGHT_XF_VEC, weight_obs_vec=WEIGHT_OBS_VEC,
                    alpha_log_vec=ALPHA_LOG_VEC, dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=frame_names, 
                    fp_folder_store=fp_folder_store, robot_name=robot_name, dt_integration=DT_INTEGRATION,
                    ths=THS, max_workers_fwd=MAX_WORKERS_FWD, method_ivp=METHOD_IVP, N=N)
    print("Start GS")
    gs.run_gs()

    print("Start fwd sim")
    gs.run_fwd_sim_all(K_P_VEC, K_V_VEC, parallel=True)

    print("Start create df")
    gs.create_result_df()
    