import os

from ps_aghf.comparison import run_all
from ps_aghf.utils import save_to_pickle

# fps_aghf = [
#     ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_12_no_obs_csv/result_paper_parallel_kinova_scenario_12_no_obs_fwd_success.csv", "line", 7),
#     ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_22_no_obs_csv/result_paper_parallel_kinova_scenario_22_no_obs_fwd_success.csv", "line", 7),
#     ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_48_no_obs_csv/result_paper_parallel_kinova_scenario_48_no_obs_fwd_success.csv", "line", 7),
#     ( "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_65_no_obs_csv/result_paper_parallel_kinova_scenario_65_no_obs_fwd_success.csv", "line", 7),
#     ("/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_no_obs_scenario_13_csv/result_paper_parallel_kinova_no_obs_scenario_13_fwd_success.csv", "line", 7)
# ]

fps_aghf = [
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_12_no_obs_csv/result_paper_parallel_kinova_scenario_12_no_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_22_no_obs_csv/result_paper_parallel_kinova_scenario_22_no_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_48_no_obs_csv/result_paper_parallel_kinova_scenario_48_no_obs_fwd_success.csv", "line", 7),
    ( "/mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_scenario_65_no_obs_csv/result_paper_parallel_kinova_scenario_65_no_obs_fwd_success.csv", "line", 7),
    ("//mnt/ws-frb/users/cesarch/storage/paper_parallel_kinova_no_obs_scenario_13_csv/result_paper_parallel_kinova_no_obs_scenario_13_fwd_success.csv", "line", 7)
]
# /mnt/ws-frb/users/cesarch/storage


fps_aligator = None

fps_croco = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_no_obs_kinova_line_and_rnea/data_table_croco.csv", "line_and_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_no_obs_kinova_x0_rnea/data_table_croco.csv", "x0_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_no_obs_kinova_zeros/data_table_croco.csv", "zeros", 7),
]

N_list = [7]
th_val = 0.05
top_k = 10
max_t_solve = 60.0
# max_u2 = 5000
scenario_name_to_max_u2 = {
    'scenario_13_no_obs': 5000,
    'scenario_12_no_obs': 5000,
    'scenario_22_no_obs': 5000,
    'scenario_65_no_obs': 5000,
    'scenario_48_no_obs'    : 5000,
}

# kp_list = [10, 100]
# kv_list = [10, 100]
kp_list = [10]
kv_list = [10]
fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

sort_col = "t_solve"
# sort_col = "u2"

scenario_name_title = [
    ('scenario_13_no_obs', "small gains: Kinova Scenario 13 no obstacles: t solve sort: "),
    ('scenario_12_no_obs', "small gains: Kinova Scenario 12 no obstacles: t solve sort:  "),
    ('scenario_22_no_obs', "small gains: Kinova Scenario 22 no obstacles: t solve sort: "),
    ('scenario_65_no_obs', "small gains: Kinova Scenario 65 no obstacles: t solve sort: "),
    ('scenario_48_no_obs', "small gains: Kinova Scenario 48 no obstacles: t solve sort: "),
]

# scenario_name_title = [
#     ('scenario_12_no_obs', "Kinova Scenario 12 no obstacles: u2 sort:  "),
#     ('scenario_22_no_obs', "Kinova Scenario 22 no obstacles: u2 sort: "),
#     ('scenario_65_no_obs', "Kinova Scenario 65 no obstacles: u2 sort: "),
#     ('scenario_13_no_obs', "Kinova Scenario 13 no obstacles: u2 sort: "),
#     ('scenario_48_no_obs', "Kinova Scenario 48 no obstacles: u2 sort: "),
# ]


for scenario_name, exp_title in scenario_name_title:
    max_u2 = scenario_name_to_max_u2[scenario_name]
    res = run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title,
                  fp_folder_store, max_t_solve, max_u2, kp_list, kv_list,
                  scenario_name=scenario_name, do_plot=True)
    fp_params = os.path.join( fp_folder_params, 
                             f"scenario_name={scenario_name}_kinova_no_obs_small_gains.pkl")
    save_to_pickle(res, fp_params)
