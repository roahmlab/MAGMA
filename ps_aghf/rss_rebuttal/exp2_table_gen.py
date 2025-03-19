# Loads csvs corresponding to kinova in 20 scenarios with obstacles
# Each csv corresponds to a run over the 20 scenarios
# We compute :
# mean, std: of
#   t_solve, inf_norm, best_u_sq_real, post_fwd_sim_constraint_checker_obs, 
# post_fwd_sim_constraint_checker_state, post_fwd_sim_constraint_checker_input,
# average_state_percentage_violation

# create success rate: inf norm <0.05 and u2 and obs satisfied
# create constraint violation: avg of average_state_percentage_violation

import os 
import pandas as pd
import numpy as np
import ipdb


fp_folders = "/mnt/ws-frb/projects/PHLAME/RSS_1_24"
# folder_names = [
#     "'" + f"rss_kinova_timing_exp2_repeat={ii}_csv"  + "'" \
#         for ii in range(10)
# ]

folder_names = [
   f"rss_kinova_timing_exp2_repeat={ii}_csv"\
        for ii in range(10)
]

get_fn_csv = lambda x: f"result_rss_kinova_timing_exp2_repeat={x}_fwd_success.csv"

# create a dataframe with everything
all_dfs = []
for ii, folder_name in enumerate(folder_names):
    fp_folder = os.path.join(fp_folders, folder_name)
    fp_csv = os.path.join(fp_folder, get_fn_csv(ii))
    df = pd.read_csv(fp_csv)
    all_dfs.append(df.copy())

# create big df
big_df = pd.concat(all_dfs, ignore_index=True)

# create success rate: inf norm <0.05 and u2 and obs satisfied
# assumed 200/200
if big_df['post_fwd_sim_constraint_checker_input'].unique()[0] != 1:
    raise("wrong assumptions")

if big_df['post_fwd_sim_constraint_checker_obs'].unique()[0] != 1:
    raise("wrong assumptions")

if big_df['inf_norm'].max() > 0.05:
    raise("wrong assumptions")

# ipdb.set_trace()


# do the intersection
# scenario_names_int = ['scenario_h_4_p7_from_aghf', 'scenario_e_10_p7_from_aghf',
#        'scenario_h_8_p7_from_aghf', 'scenario_e_5_p7_from_aghf',
#        'scenario_h_7_p7_from_aghf', 'scenario_e_6_p7_from_aghf',
#        'scenario_h_1_p7_from_aghf', 'scenario_h_3_p7_from_aghf',
#        'scenario_e_7_p7_from_aghf', 'scenario_e_1_p7_from_aghf',
#        'scenario_e_8_p7_from_aghf', 'scenario_e_2_p7_from_aghf',
#        'scenario_h_2_p7_from_aghf']

# Choose the scenarios for the intersection

# Selection for time_budget = 3.0s
# scenario_names_int = ['scenario_h_3_p7_from_aghf', 'scenario_h_6_p7_from_aghf', 
#                       'scenario_h_9_p7_from_aghf', 'scenario_e_4_p7_from_aghf', 
#                       'scenario_e_5_p7_from_aghf', 'scenario_e_8_p7_from_aghf', 
#                       'scenario_e_1_p7_from_aghf', 'scenario_e_6_p7_from_aghf', 
#                       'scenario_h_8_p7_from_aghf', 'scenario_e_3_p7_from_aghf', 
#                       'scenario_e_2_p7_from_aghf', 'scenario_h_5_p7_from_aghf',
#                         'scenario_h_7_p7_from_aghf', 
#                         'scenario_e_10_p7_from_aghf', 
#                         'scenario_e_7_p7_from_aghf']

# Selection for time_budget = 1.0s
# scenario_names_int = ['scenario_h_3_p7_from_aghf', 'scenario_h_6_p7_from_aghf',
#                       'scenario_h_9_p7_from_aghf', 'scenario_e_4_p7_from_aghf', 
#                       'scenario_e_5_p7_from_aghf', 'scenario_e_1_p7_from_aghf', 
#                       'scenario_e_6_p7_from_aghf', 'scenario_h_8_p7_from_aghf', 
#                       'scenario_h_5_p7_from_aghf', 'scenario_h_7_p7_from_aghf',
#                         'scenario_e_10_p7_from_aghf', 'scenario_e_7_p7_from_aghf']

# Consider all the scenarios
# scenario_names_int = ['scenario_e_9_p7_from_aghf', 'scenario_h_4_p7_from_aghf', 
#                         'scenario_h_3_p7_from_aghf', 'scenario_h_1_p7_from_aghf',
#                         'scenario_e_2_p7_from_aghf', 'scenario_h_9_p7_from_aghf',
#                         'scenario_e_1_p7_from_aghf', 'scenario_e_5_p7_from_aghf', 
#                         'scenario_h_5_p7_from_aghf', 'scenario_h_6_p7_from_aghf',
#                         'scenario_e_6_p7_from_aghf', 'scenario_h_8_p7_from_aghf', 
#                         'scenario_e_8_p7_from_aghf', 'scenario_h_2_p7_from_aghf',
#                         'scenario_h_10_p7_from_aghf', 'scenario_e_7_p7_from_aghf',
#                         'scenario_e_3_p7_from_aghf', 'scenario_e_10_p7_from_aghf', 
#                         'scenario_e_4_p7_from_aghf', 'scenario_h_7_p7_from_aghf']
# ipdb.set_trace()

# to only report the intersection
# big_df = big_df[big_df['scenario_name'].isin(scenario_names_int)]
# COMMENTED: means that we are considering all the trials

# mean, std: of
#   t_solve, inf_norm, best_u_sq_real, post_fwd_sim_constraint_checker_obs, 
# post_fwd_sim_constraint_checker_state, post_fwd_sim_constraint_checker_input,
# average_state_percentage_violation

# ipdb.set_trace()
columns_of_interest = [
    "t_solve", 
    "inf_norm", 
    "best_u_sq_real", 
    "post_fwd_sim_constraint_checker_obs", 
    "post_fwd_sim_constraint_checker_state", 
    "post_fwd_sim_constraint_checker_input", 
    "average_state_percentage_violation"
]

assert((big_df['post_fwd_sim_constraint_checker_input']==1).all())
# print(f"sucess rate: len(scenario_names_int)")
# Compute the min and standard deviation
mean_values = big_df[columns_of_interest].mean()
std_values = big_df[columns_of_interest].std()

# Rename the indices dynamically for mean and standard deviation
mean_values.index = [f"mean_of_{col}" for col in mean_values.index]
std_values.index = [f"std_of_{col}" for col in std_values.index]

# Combine the results into a single DataFrame
result = pd.DataFrame([mean_values, std_values]).T.reset_index()

# ipdb.set_trace()
# Rename the columns of the resulting DataFrame
# result.columns = ['Variable', 'Value']
print(result)
ipdb.set_trace()
# ipdb.set_trace()
