
import os 
import pandas as pd
import numpy as np
import ipdb

# fp_folders = "/mnt/ws-frb/projects/PHLAME/RSS_timing_jul_11"
# fp_folders = "/mnt/ws-frb/projects/PHLAME/RSS_timing_jul_15_phlame"

fp_folders = \
    "/mnt/ws-frb/projects/PHLAME/IJRR_timing_exp3_p1_p2_ts=1_0_tol_ijrr_new_tolerance"

folder_names = [
   f"post_rss_kinova_timing_exp3_repeat={ii}_csv"\
        for ii in range(10)
]

get_fn_csv = lambda x: f"result_post_rss_kinova_timing_exp3_repeat={x}_fwd_success.csv"

# create a dataframe with everything
all_dfs = []
for ii, folder_name in enumerate(folder_names):
    fp_folder = os.path.join(fp_folders, folder_name)
    fp_csv = os.path.join(fp_folder, get_fn_csv(ii))
    df = pd.read_csv(fp_csv)
    all_dfs.append(df.copy())
    
big_df = pd.concat(all_dfs, ignore_index=True)



groups = big_df.groupby(["scenario_name"])

for name, group in groups:
    print(name)
    # if name[0] == 'scene_018':
    #     print('scene_018 failed to solve')
    #     continue
    average_solve_time = group["t_solve"].mean()
    std_dev_solve_time = group["t_solve"].std()
    state_percentage_vio = group["average_state_percentage_violation"].mode().item()
    num_box_vio = group["number_box_obs_vio"].mode().item()
    u_sq = group["best_u_sq_real"].mode().item()
    # breakpoint()
    # breakpoint()
    print(f"average solve time = {average_solve_time}, std dev solve time = {std_dev_solve_time}, num_box_vio = {num_box_vio}, state_pct_vio = {state_percentage_vio}, u_sq = {u_sq}")


ipdb.set_trace()

