import os
import pandas as pd
import ipdb
import numpy as np
import aligator

from aligator_wrapper.grid_search import GridSearch
from .common import custom_run_aligator

METHOD_IVP = "BDF"
TH = 0.25
MAX_WORKERS_SOLVE = 1
MAX_WORKERS_FWD = 1
TIMEOUT = 60 * 5
T_TOTAL = 2.0
DT_INT = 1e-2

########
num_repeats = 10
########

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/025_single_param_digit"
N_to_fp_urdf = {ii: os.path.abspath(os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf")) \
                for ii in range(1, 6)}
N_to_fp_urdf[7] = os.path.abspath( os.path.join( os.getcwd(), "..", "..","AGHF_comparisons/urdfs/kinova.urdf" ) )
N_to_fp_urdf[22] = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )

N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}
N_to_j_type[7] = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')
N_to_j_type[22] = (2 * np.ones(shape=(22, 1))).astype(dtype=np.double, order='F')

N_to_frame_names = {ii: [f"joint_{jj}" for jj in range(1, ii + 1)] for ii in range(1, 6)}
N_to_frame_names[7] = [f"joint_{ii}" for ii in range(1, 7 + 1)]
frame_names_digit = ['left_toe_roll', 'left_toe_pitch', 'left_tarsus', 'left_knee', 'left_hip_pitch', 
               'left_hip_yaw', 'left_hip_roll', 'left_shoulder_roll', 'left_shoulder_pitch', 
               'left_shoulder_yaw', 'left_elbow', 'right_hip_roll', 'right_hip_yaw', 'right_hip_pitch', 
               'right_knee', 'right_tarsus', 'right_toe_pitch', 'right_toe_roll', 'right_shoulder_roll',
               'right_shoulder_pitch', 'right_shoulder_yaw', 'right_elbow']
N_to_frame_names[22] = frame_names_digit
N_to_robot_name = {
    7: "kinova_gen3",
    22: "digit_pinned",
}

N_to_folder_scenarios = {}
N_to_folder_scenarios[7] = os.path.abspath( os.path.join( os.getcwd(), "..", "..","AGHF_comparisons/kinova_hard_obstacles" ) )
N_to_folder_scenarios[22] = os.path.abspath( os.path.join( os.getcwd(), "..", "..","AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

method_int = "BDF"
lam_fn = lambda scenario_name, n_repeat, N: \
    f"paper_alig_single_param_seq_N={N}_scenario_name={scenario_name}_n_repeat={n_repeat}".replace("name=", "n=")
    
    
N_to_scenario_names = {
    # 7: [
    #     'test_easy_1', 
    #     'test_easy_2', 
    #     'test_easy_3',
    #     'test_easy_4',
    #     'test_easy_5',
    #     'test_easy_6', 
    #     'test_easy_7', 
    #     'test_easy_8',
    #     'test_easy_9', 
    #     'test_easy_10',
    #     # 'test_hard_1', 
    #     # 'test_hard_2', 
    #     # 'test_hard_3',
    #     # 'test_hard_4', 
    #     # 'test_hard_5',
    #     # 'test_hard_6', 
    #     # 'test_hard_7', 
    #     # 'test_hard_8',
    #     # 'test_hard_9', 
    #     # 'test_hard_10'
    # ],
    22: [
        # "scenario_2",
        "scenario_4",
        "scenario_6",
        "scenario_8",
    ],
}

N_to_fn_param = {
    22: "best_avg_cons_digit_obs_t_solve_025.pkl",
}

base_fp_folder = os.path.abspath( os.path.join( os.getcwd(), "timing_scripts", "storage_025_digit"))

N_list = [22]

for N in N_list:
    fn_param = N_to_fn_param[N]
    fp_param = os.path.join(fp_folder_params, fn_param)
    param_alig = pd.read_pickle(fp_param)['alig']
    fp_urdf = N_to_fp_urdf[N]
    j_type = N_to_j_type[N]
    fp_folder_scenarios = N_to_folder_scenarios[N]

    
    for scenario_name in N_to_scenario_names[N]:
        param_alig['scenario_name'] = scenario_name
        
        for n_repeat in range(num_repeats):
            print(f"scenario_name: {scenario_name}, N={N}")
            fn_folder = lam_fn(scenario_name, n_repeat, N)
            
            custom_run_aligator(param_alig, N, N_to_fp_urdf, N_to_j_type, N_to_frame_names, 
                                N_to_robot_name, base_fp_folder, fn_folder, fp_folder_scenarios, 
                                TIMEOUT, MAX_WORKERS_SOLVE, T_TOTAL, DT_INT, TH, MAX_WORKERS_FWD,
                                METHOD_IVP)