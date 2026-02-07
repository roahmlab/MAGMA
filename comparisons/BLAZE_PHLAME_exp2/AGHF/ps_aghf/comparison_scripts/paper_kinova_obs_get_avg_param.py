"""
Given the Grid search on 5 scenarios choose a single best parameter:
1. Filter all experiments where the results was succesful.
2. Choose the parameter that yields the best t_solve across the 5 scenarios
"""

import os

from ps_aghf.comparison import get_avg_best_param
from ps_aghf.utils import save_to_pickle
import ipdb

fps_aghf = [
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_12_obs_csv/result_paper_parallel_kinova_scenario_12_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_22_obs_csv/result_paper_parallel_kinova_scenario_22_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_48_obs_csv/result_paper_parallel_kinova_scenario_48_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_65_obs_csv/result_paper_parallel_kinova_scenario_65_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_13_obs_csv/result_paper_parallel_kinova_scenario_13_obs_fwd_success.csv", "line", 7)
]

fps_aligator = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_line_and_rnea/data_table_alig.csv", "line_and_rnea",7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_x0_rnea_rollout/data_table_alig.csv", "x0_rnea_rollout",7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_zeros/data_table_alig.csv", "zeros",7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_zeros_u_rollout_x/data_table_alig.csv", "zeros_u_rollout_x",7),
]

fps_croco = None

N = 7
th_val = 0.05
max_t_solve = 500
max_u2 = 5_000

kp_list = [10]
kv_list = [10]

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param/"

sort_col = "t_solve"
# sort_col = "u2"


scenario_names = ['scenario_12', 'scenario_22', 'scenario_48',
       'scenario_65', 'scenario_13']
filter_collision = True

best_param_aghf, best_param_croco, best_param_alig = \
    get_avg_best_param(fps_aghf, fps_aligator, 
                       fps_croco, th_val, sort_col, N, max_t_solve, 
                       max_u2, kp_list, kv_list, scenario_names, 
                       filter_collision=filter_collision)

res = {
    'aghf': best_param_aghf,
    'croco': best_param_croco,
    'alig': best_param_alig,
}
res['aghf']['s_max'] = 0.1

fp_param = os.path.join(fp_folder_params, f"best_avg_kinova_cons_sort_{sort_col}.pkl")
# ipdb.set_trace()
save_to_pickle(res, fp_param)