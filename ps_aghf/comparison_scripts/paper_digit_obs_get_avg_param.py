"""
Given the Grid search on 5 scenarios choose a single best parameter:
1. Filter all experiments where the results was succesful.
2. Choose the parameter that yields the best t_solve across the 5 scenarios
"""

import os

from ps_aghf.comparison import get_avg_best_param
from ps_aghf.utils import save_to_pickle

fps_aghf = [
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_digit_obs_scenario_2_csv/result_paper_parallel_digit_obs_scenario_2_fwd_success.csv", "line", 22),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_digit_obs_scenario_4_csv/result_paper_parallel_digit_obs_scenario_4_fwd_success.csv", "line", 22),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_digit_obs_scenario_6_csv/result_paper_parallel_digit_obs_scenario_6_fwd_success.csv", "line", 22),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_digit_obs_scenario_8_csv/result_paper_parallel_digit_obs_scenario_8_fwd_success.csv", "line", 22),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_digit_obs_scenario_10_csv/result_paper_parallel_digit_obs_scenario_10_fwd_success.csv", "line", 22),
]

fps_aligator = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_line_and_rnea/data_table_alig.csv", "line_and_rnea", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_x0_rnea_rollout/data_table_alig.csv", "x0_rnea_rollout", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_zeros/data_table_alig.csv", "zeros", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_zeros_u_rollout_x/data_table_alig.csv", "zeros_u_rollout_x", 22),
]

fps_croco = None

N = 22
th_val = 0.05
max_t_solve = 500
max_u2 = 100_000

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param/"

kp_list = [100]
kv_list = [100]

sort_col = "t_solve"
# sort_col = "u2"

scenario_names = ["scenario_2", "scenario_4", "scenario_6", "scenario_8"]
filter_collision = True

best_param_aghf, best_param_croco, best_param_alig = get_avg_best_param(fps_aghf, fps_aligator, 
                                                                        fps_croco, th_val, 
                                                                        sort_col, N, max_t_solve, 
                                                                        max_u2, kp_list, kv_list, 
                                                                        scenario_names)
res = {
    'aghf': best_param_aghf,
    'croco': best_param_croco,
    'alig': best_param_alig,
}

fp_param = os.path.join(fp_folder_params, f"best_avg_cons_digit_obs_{sort_col}.pkl")
save_to_pickle(res, fp_param)