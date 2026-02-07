import os
import multiprocessing as mp
import aligator
import numpy as np
from aligator_wrapper.grid_search import GridSearch
import ipdb

# FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/RSS_PHLAME2_scenarios" ) )
FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/RSS_PHLAME2_scenarios/pendulum_from_aghf_soln" ) )
#######################333#######################333#######################333
N = 4
#######################333#######################333#######################333
N_to_fp_urdf = {ii: os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf") \
                for ii in range(1, 6)}
FP_URDF = N_to_fp_urdf[N]


MAX_WORKERS_SOLVE = 1
T_TOTAL = 2.0
N_to_frame_names = {ii: [f"joint_{jj}" for jj in range(1, ii + 1)] for ii in range(1, 6)}
FRAME_NAMES = N_to_frame_names[N]
N_to_folder_store = {ii: f"paper_parallel_pendulum_links_{ii}" for ii in range(1, 6)}
N_to_robot_name = {
    1: "custom_single_pendulum",
    2: "custom_double_pendulum",
    3: "custom_triple_pendulum",
    4: "custom_four_pendulum",
    5: "custom_five_pendulum",
}
# N_to_scenario_name = {ii: f"scenario_pendulum_swingup_n_links={ii}" for ii in range(1, 6)}
N_to_scenario_name = {
    1: 'pendulum_scenario_from_aghf_soln_p=5_N=1',
    2: 'pendulum_scenario_from_aghf_soln_p=7_N=2',
    3: 'pendulum_scenario_from_aghf_soln_p=5_N=3',
    4: 'pendulum_scenario_from_aghf_soln_p=5_N=4',
    5: 'pendulum_scenario_from_aghf_soln_p=5_N=5',
}

N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}
N_to_j_type[7] = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')
N_to_j_type[22] = (2 * np.ones(shape=(22, 1))).astype(dtype=np.double, order='F')
j_type = N_to_j_type[N]
ROBOT_NAME = N_to_robot_name[N]
DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"
MAX_WORKERS_FWD = 1

# Test run
TIMEOUT = 50
#######################333#######################333#######################333
WEIGHT_U_VEC = [1e-3]
WEIGHT_X_VEC = [1]
WEIGHT_XF_VEC = [1e-4]
DT_VEC = [1e-2]
TOL_VEC = [1e-2]
MU_INIT_ALIGATOR_VEC = [1e-7]
MAX_ITERS_ALIGATOR_VEC = [5000]
#######################333#######################333#######################333
MAX_THREADS_ALIGATOR = 1
VERBOSE_LEVEL_ALIGATOR = aligator.VerboseLevel.QUIET
K_P_VEC = [100]
K_V_VEC = [100]
SCENARIO_NAMES = [N_to_scenario_name[N]]
MODE_INIT_GUESS_LIST = ["from_trajectory"]
TOL_POS_VEC = [0.05]
TOL_VEL_VEC = [0.05]
TOL_INP_VEC = [0.05]
TOL_OBS_VEC = [0.05]
ignored_state = False
ignored_input = False
ignored_obs = True

###########
BASE_FN_FOLDER_STORE = N_to_folder_store[N]
############
FP_FOLDER_STORE = "/mnt/ws-frb/projects/PHLAME/RSS_timing_1_23/pendulum_exp1_alig"
FOLDER_NAME = f"rss_pen_{N}"
t_solve_list = []
n_repeats = 10
for mode_init_guess in MODE_INIT_GUESS_LIST:
    for _ in range(n_repeats):
        fp_folder_store = os.path.abspath( os.path.join( os.getcwd(), "storage", BASE_FN_FOLDER_STORE + f"_{mode_init_guess}"))
        print("fp_folder_store: ", fp_folder_store)


        gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=FP_URDF, timeout=TIMEOUT, max_workers_solve=MAX_WORKERS_SOLVE, 
                        scenario_names=SCENARIO_NAMES, k_p_vec=K_P_VEC, k_v_vec=K_V_VEC, weight_u_vec=WEIGHT_U_VEC, weight_x_vec=WEIGHT_X_VEC, 
                        weight_xf_vec=WEIGHT_XF_VEC, dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=FRAME_NAMES, fp_folder_store=fp_folder_store, 
                        robot_name=ROBOT_NAME, dt_integration=DT_INTEGRATION, ths=THS, max_workers_fwd=MAX_WORKERS_FWD, method_ivp=METHOD_IVP, 
                        N=len(FRAME_NAMES), tol_vec=TOL_VEC, mu_init_vec=MU_INIT_ALIGATOR_VEC,max_iters_vec=MAX_ITERS_ALIGATOR_VEC, 
                        max_threads_aligator=MAX_THREADS_ALIGATOR, verbose_level_aligator=VERBOSE_LEVEL_ALIGATOR, mode_init_guess=mode_init_guess, j_type=j_type,
                        tol_pos_vec = TOL_POS_VEC, tol_vel_vec = TOL_VEL_VEC, tol_inp_vec = TOL_INP_VEC, tol_obs_vec = TOL_OBS_VEC, 
                        ignored_state=ignored_state, ignored_input=ignored_input, ignored_obs=ignored_obs)

        print("MAX_WORKERS_SOLVE: ", MAX_WORKERS_SOLVE)

        print("Start GS")
        gs.run_gs(using_pool=True)

        print("Start fwd sim")
        gs.run_fwd_sim_all(K_P_VEC, K_V_VEC, parallel=True)

        print("Start create df")
        df = gs.create_result_df()
        print(df[['t_solve', 'cons_checker_fws', 'inf_norm']])
        t_solve_list.append(df['t_solve'].iloc[0])
    
vec = np.array(t_solve_list)
print(f"t solve avg: {np.mean(vec)} \t t solve std: {np.std(vec)}")