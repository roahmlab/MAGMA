import os

from ps_aghf.comparison import run_all
from ps_aghf.utils import save_to_pickle

# Scenario step
fps_aghf = {"line": "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_digit_no_obs_scenario_step_csv/result_paper_parallel_digit_no_obs_scenario_step_fwd_success.csv"}
fps_aligator = None
fps_croco = [
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_step_line_and_rnea/data_table_croco.csv", "line_and_rnea", 22 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_step_x0_rnea/data_table_croco.csv", "x0_rnea", 22 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_step_zeros/data_table_croco.csv", "zeros", 22 ),
]

N_list = [22]
th_val = 0.05
top_k = 10
max_t_solve = 500
max_u2 = 100_000
sort_col = "t_solve"
exp_title = "large gains: Digit step no obstacle: "
fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

# kp_list = [10, 100]
# kv_list = [10, 100]
# kp_list = [10]
# kv_list = [10]
kp_list = [100]
kv_list = [100]

res = run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store, max_t_solve, max_u2,
        kp_list, kv_list, do_plot=True)
fp_params = os.path.join(fp_folder_params, f"digit_step_no_obstacles_large_gains.pkl")
save_to_pickle(res, fp_params)
    

