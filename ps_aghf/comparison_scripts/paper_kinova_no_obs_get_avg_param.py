"""
Given the Grid search on 5 scenarios choose a single best parameter:
1. Filter all experiments where the results was succesful.
2. Choose the parameter that yields the best t_solve across the 5 scenarios
"""

import os

from ps_aghf.comparison import get_avg_best_param
from ps_aghf.utils import save_to_pickle

fps_aghf = [
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_12_no_obs_csv/result_paper_parallel_kinova_scenario_12_no_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_22_no_obs_csv/result_paper_parallel_kinova_scenario_22_no_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_48_no_obs_csv/result_paper_parallel_kinova_scenario_48_no_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_65_no_obs_csv/result_paper_parallel_kinova_scenario_65_no_obs_fwd_success.csv", "line", 7),
    ("/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_no_obs_scenario_13_csv/result_paper_parallel_kinova_no_obs_scenario_13_fwd_success.csv", "line", 7)
]

fps_aligator = None

fps_croco = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_no_obs_kinova_line_and_rnea/data_table_croco.csv", "line_and_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_no_obs_kinova_x0_rnea/data_table_croco.csv", "x0_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_no_obs_kinova_zeros/data_table_croco.csv", "zeros", 7),
]

N = 7
th_val = 0.05
top_k = 10
max_t_solve = 60.0
max_u2 = 5_000

kp_list = [10]
kv_list = [10]

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param/"
sort_col = "t_solve"
scenario_names = ['scenario_12_no_obs', 'scenario_22_no_obs', 'scenario_48_no_obs',
       'scenario_65_no_obs', 'scenario_13_no_obs']

best_param_aghf, best_param_croco, best_param_alig = get_avg_best_param(fps_aghf, fps_aligator, 
                                                                        fps_croco, th_val, top_k, 
                                                                        sort_col, N, max_t_solve, 
                                                                        max_u2, kp_list, kv_list, 
                                                                        scenario_names)
res = {
    'aghf': best_param_aghf,
    'croco': best_param_croco,
    'alig': best_param_alig,
}

fp_param = os.path.join(fp_folder_params, "best_avg_kinova_unc_sort_t_solve.pkl")
save_to_pickle(res, fp_param)