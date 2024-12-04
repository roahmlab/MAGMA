import os

from ps_aghf.comparison import get_avg_best_param
from ps_aghf.utils import save_to_pickle
import ipdb

# Scenario step
fps_aghf = {"line": "/mnt/ws-frb/users/cesarch/storage/paper_parallel_digit_no_obs_scenario_step_csv/result_paper_parallel_digit_no_obs_scenario_step_fwd_success.csv"}

fps_aligator = None
fps_croco = [
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_step_line_and_rnea/data_table_croco.csv", "line_and_rnea", 22 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_step_x0_rnea/data_table_croco.csv", "x0_rnea", 22 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_scenario_step_zeros/data_table_croco.csv", "zeros", 22 ),
]

N = 22
th_val = 0.05
top_k = 10
max_t_solve = 500
max_u2 = 100_000

fp_folder_params = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/single_param/"

kp_list = [100]
kv_list = [100]

sort_col = "t_solve"
# sort_col = "u2"

scenario_names = ["scenario_2", "scenario_4", "scenario_6", "scenario_8"]
# These scenario_names are not being used if there are no obstacles.
# we are just taking all the scenarios from the .csv

filter_collision = False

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
# ipdb.set_trace()
fp_param = os.path.join(fp_folder_params, f"best_avg_unc_digit_{sort_col}.pkl")
save_to_pickle(res, fp_param)