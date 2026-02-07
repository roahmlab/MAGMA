import os

from ps_aghf.comparison import run_all

fps_aghf = {"line": "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_scenario_65_obs_csv/result_paper_parallel_kinova_scenario_65_obs_fwd_success_CORR.csv"}

fps_aligator = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_line_and_rnea/data_table_alig.csv", "line_and_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_x0_rnea_rollout/data_table_alig.csv", "x0_rnea_rollout", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_zeros/data_table_alig.csv", "zeros", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage/paper_kinova_sc_65_obs_zeros_u_rollout_x/data_table_alig.csv", "zeros_u_rollout_x", 7),
]

fps_croco = [
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_65_obs_kinova_line_and_rnea/data_table_croco.csv", "line_and_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_65_obs_kinova_x0_rnea/data_table_croco.csv", "x0_rnea", 7),
    ("/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_65_obs_kinova_zeros/data_table_croco.csv", "zeros", 7),
]

N_list = [7]
th_val = 0.05
top_k = 10
max_t_solve = 500
max_u2 = 100_000
sort_col = "t_solve"
exp_title = "Kinova scenario 65, with obstacles"
fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
kp_list = [10, 100]
kv_list = [10, 100]
filter_collision = True
ylog = True
run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store, max_t_solve, max_u2,
        kp_list, kv_list, filter_collision, ylog)

