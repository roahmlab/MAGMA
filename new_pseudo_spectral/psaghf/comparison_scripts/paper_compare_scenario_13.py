
# AGHF
# /home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage
# paper_parallel_digit_no_obs_scenario_step
# paper_parallel_digit_no_obs_scenario_step_csv
# paper_parallel_digit_obs_scenario_1
# paper_parallel_digit_obs_scenario_1_csv
# paper_parallel_kinova_no_obs_scenario_13
# paper_parallel_kinova_no_obs_scenario_13_csv
# paper_parallel_kinova_scenario_65_obs
# paper_parallel_kinova_scenario_65_obs_csv

# Croco
# /home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage
# paper_parallel_digit_step_scenario_1_line_and_rnea
# paper_parallel_digit_step_scenario_1_x0_rnea
# paper_parallel_digit_step_scenario_1_zeros
# paper_parallel_scenario_13_no_obs_kinova_line_and_rnea
# paper_parallel_scenario_13_no_obs_kinova_x0_rnea
# paper_parallel_scenario_13_no_obs_kinova_zeros
# paper_parallel_scenario_65_obs_kinova_line_and_rnea
# paper_parallel_scenario_65_obs_kinova_x0_rnea
# paper_parallel_scenario_65_obs_kinova_zeros
# paper_parallel_scenario_step_line_and_rnea
# paper_parallel_scenario_step_x0_rnea
# paper_parallel_scenario_step_zeros

# Aligator
# /home/cesarch/repos/AGHF/AGHF_comparisons/aligator/storage
# paper_digit_sc_1_obs_line_and_rnea
# paper_digit_sc_1_obs_x0_rnea_rollout
# paper_digit_sc_1_obs_zeros
# paper_digit_sc_1_obs_zeros_u_rollout_x
# paper_kinova_sc_65_obs_line_and_rnea
# paper_kinova_sc_65_obs_x0_rnea_rollout
# paper_kinova_sc_65_obs_zeros
# paper_kinova_sc_65_obs_zeros_u_rollout_x



import os

from ps_aghf.comparison import run_all

# Scenario 13
fps_aghf = {"line": 
    "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_kinova_no_obs_scenario_13_csv/result_paper_parallel_kinova_no_obs_scenario_13_fwd_success.csv"}
fps_aligator = None
fps_croco = [
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_13_no_obs_kinova_line_and_rnea/data_table_croco.csv", "line_and_rnea", 7 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_13_no_obs_kinova_x0_rnea/data_table_croco.csv", "x0_rnea", 7 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_13_no_obs_kinova_zeros/data_table_croco.csv", "zeros", 7 ),
]

N_list = [7]
th_val = 0.05
top_k = 10
max_t_solve = 60.0
max_u2 = 5000
sort_col = "t_solve"
exp_title = "Kinova scenario 13 no obstacle: "
fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
kp_list = [10, 100]
kv_list = [10, 100]
run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store, max_t_solve, max_u2,
        kp_list, kv_list)

