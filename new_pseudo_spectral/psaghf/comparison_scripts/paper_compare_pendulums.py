
import os
import ipdb

from ps_aghf.comparison import run_all
from ps_aghf.utils import save_to_pickle



# Pendulums
fps_aghf = {"line": "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/storage/paper_parallel_1_5_swingup_csv/result_paper_parallel_1_5_swingup_fwd_success.csv"}
fps_aligator = None
fps_croco = [
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_1_line_and_rnea/data_table_croco.csv", "line_and_rnea", 1 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_2_line_and_rnea/data_table_croco.csv", "line_and_rnea", 2 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_3_line_and_rnea/data_table_croco.csv", "line_and_rnea", 3 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_4_line_and_rnea/data_table_croco.csv", "line_and_rnea", 4 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_5_line_and_rnea/data_table_croco.csv", "line_and_rnea", 5 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_1_x0_rnea/data_table_croco.csv", "x0_rnea", 1 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_2_x0_rnea/data_table_croco.csv", "x0_rnea", 2),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_3_x0_rnea/data_table_croco.csv", "x0_rnea", 3 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_4_x0_rnea/data_table_croco.csv", "x0_rnea", 4 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_5_x0_rnea/data_table_croco.csv", "x0_rnea", 5 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_1_zeros/data_table_croco.csv", "zeros", 1 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_2_zeros/data_table_croco.csv", "zeros", 2 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_3_zeros/data_table_croco.csv", "zeros", 3 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_4_zeros/data_table_croco.csv", "zeros", 4 ),
    ( "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/paper_parallel_pendulum_links_5_zeros/data_table_croco.csv", "zeros", 5 ),
]

N_list = [1, 2, 3, 4, 5]
th_val = 0.05
top_k = 10
max_t_solve = 10.0
max_u2 = 100_000
sort_col = "t_solve"
exp_title = "small gains: Pendulum swingup: "
fp_folder_store = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/figures/"
fp_folder_params = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

# kp_list = [10, 100]
# kv_list = [10, 100]

kp_list = [10]
kv_list = [10]

res = run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store, max_t_solve, max_u2,
        kp_list, kv_list, do_plot=True)

fp_params = os.path.join(fp_folder_params, "pendulum_params_small_gains.pkl")
save_to_pickle(res, fp_params)




