import os

from ps_aghf.comparison import run_all
from ps_aghf.utils import save_to_pickle

fps_aghf = [
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_12_obs_csv/result_paper_parallel_kinova_scenario_12_obs_fwd_success.csv", "line", 7),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_22_obs_csv/result_paper_parallel_kinova_scenario_22_obs_fwd_success.csv", "line", 7),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_48_obs_csv/result_paper_parallel_kinova_scenario_48_obs_fwd_success.csv", "line", 7),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_65_obs_csv/result_paper_parallel_kinova_scenario_65_obs_fwd_success.csv", "line", 7),
    ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_13_obs_csv/result_paper_parallel_kinova_scenario_13_obs_fwd_success.csv", "line", 7)
]

fps_aligator = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_line_and_rnea/data_table_alig.csv", "line_and_rnea",7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_x0_rnea_rollout/data_table_alig.csv", "x0_rnea_rollout",7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_zeros/data_table_alig.csv", "zeros",7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_scenario_obs_solve_zeros_u_rollout_x/data_table_alig.csv", "zeros_u_rollout_x",7),
]

fps_croco = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_obs_kinova_line_and_rnea/data_table_croco.csv", "line_and_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_obs_kinova_x0_rnea/data_table_croco.csv", "x0_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_obs_kinova_zeros/data_table_croco.csv", "zeros", 7),
]



N_list = [7]
th_val = 0.05
top_k = 10
max_t_solve = 500
max_u2 = 100_000

# kp_list = [10, 100]
# kv_list = [10, 100]
kp_list = [10]
kv_list = [10]

filter_collision = True
ylog = True
filter_collision = True

scenario_name_title = [
    ('scenario_22', "small gains: Kinova Scenario 22 sort by time to solve with obstacles: "),
    ('scenario_12', "small gains: Kinova Scenario 12 sort by time to solve with obstacles: "),
    ('scenario_65', "small gains: Kinova Scenario 65 sort by time to solve with obstacles: "),
    ('scenario_13', "small gains: Kinova Scenario 13 sort by time to solve with obstacles: "),
    ('scenario_48', "small gains: Kinova Scenario 48 sort by time to solve with obstacles: "),
]
sort_col = "t_solve"


# scenario_name_title = [
#     ('scenario_12', "Kinova Scenario 12 sort by u2 to solve with obstacles: "),
#     ('scenario_22', "Kinova Scenario 22 sort by u2 to solve with obstacles: "),
#     ('scenario_65', "Kinova Scenario 65 sort by u2 to solve with obstacles: "),
#     ('scenario_13', "Kinova Scenario 13 sort by u2 to solve with obstacles: "),
#     ('scenario_48', "Kinova Scenario 48 sort by u2 to solve with obstacles: "),
# ]
# sort_col = "u2"

fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

for scenario_name, exp_title in scenario_name_title:
    res = run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store, max_t_solve, max_u2,
            kp_list, kv_list, filter_collision=filter_collision, scenario_name=scenario_name, do_plot=False)
    fp_params = os.path.join( fp_folder_params, f"scenario_name={scenario_name}_kinova_obs_small_gains.pkl")
    save_to_pickle(res, fp_params)            