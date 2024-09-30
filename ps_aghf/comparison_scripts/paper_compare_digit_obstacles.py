import os

from ps_aghf.comparison import run_all
from ps_aghf.utils import save_to_pickle

# FOLDER_AGHF = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage"

fps_aghf = [
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_2_csv/result_paper_parallel_digit_obs_scenario_2_fwd_success.csv", "line", 22),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_4_csv/result_paper_parallel_digit_obs_scenario_4_fwd_success.csv", "line", 22),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_6_csv/result_paper_parallel_digit_obs_scenario_6_fwd_success.csv", "line", 22),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_8_csv/result_paper_parallel_digit_obs_scenario_8_fwd_success.csv", "line", 22),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_obs_scenario_10_csv/result_paper_parallel_digit_obs_scenario_10_fwd_success.csv", "line", 22),
]

fps_aligator = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_line_and_rnea/data_table_alig.csv", "line_and_rnea", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_x0_rnea_rollout/data_table_alig.csv", "x0_rnea_rollout", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_zeros/data_table_alig.csv", "zeros", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_digit_scenarios_2_11_obs_solve_only_zeros_u_rollout_x/data_table_alig.csv", "zeros_u_rollout_x", 22),
]

fps_croco = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_2_11_obstacles_line_and_rnea/data_table_croco.csv", "line_and_rnea", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_2_11_obstacles_x0_rnea/data_table_croco.csv", "x0_rnea", 22),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_digit_step_scenario_2_11_obstacles_zeros/data_table_croco.csv", "zeros", 22),
]


N_list = [22]
th_val = 0.05
top_k = 10
max_t_solve = 500
max_u2 = 100_000

fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

# kp_list = [10, 100]
# kv_list = [10, 100]
kp_list = [100]
kv_list = [100]

filter_collision = True
ylog = False


sort_col = "t_solve"
scenario_name_title = [
    ('scenario_2',  "large gains: Digit Scenario  2 with obstacles: "),
    ('scenario_4',  "large gains: Digit Scenario  4 with obstacles: "),
    ('scenario_6',  "large gains: Digit Scenario  6 with obstacles: "),
    ('scenario_8',  "large gains: Digit Scenario  8 with obstacles: "),
]


# sort_col = "u2"
# scenario_name_title = [
#     ('scenario_2',  "Digit Scenario  2 with obstacles sort by u2: "),
#     ('scenario_4',  "Digit Scenario  4 with obstacles sort by u2: "),
#     ('scenario_6',  "Digit Scenario  6 with obstacles sort by u2: "),
#     ('scenario_8',  "Digit Scenario  8 with obstacles sort by u2: "),
# ]


for scenario_name, exp_title in scenario_name_title:
    res = run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store, max_t_solve, max_u2,
            kp_list, kv_list, ylog=ylog, filter_collision=filter_collision, scenario_name=scenario_name, do_plot=False)
    fp_params = os.path.join(fp_folder_params, f"scenario_name={scenario_name}-digit_obstacles_large_gains.pkl")
    save_to_pickle(res, fp_params)
        