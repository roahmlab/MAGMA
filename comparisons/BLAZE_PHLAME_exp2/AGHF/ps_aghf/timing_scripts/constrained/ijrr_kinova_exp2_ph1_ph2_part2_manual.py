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

columns_of_interest = [
    "t_solve", 
    "inf_norm", 
    "best_u_sq_real", 
    "post_fwd_sim_constraint_checker_obs", 
    "post_fwd_sim_constraint_checker_state", 
    "post_fwd_sim_constraint_checker_input", 
    "average_state_percentage_violation"
]

fp_folders = "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2"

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

# scenarios consider


# create big df
big_df = pd.concat(all_dfs, ignore_index=True)

cols_criteria = ['post_fwd_sim_constraint_checker_input',
                 'post_fwd_sim_constraint_checker_obs',
                 'post_fwd_sim_constraint_checker_state',
                 ]

cols_violation = ['average_state_percentage_violation', 'average_obs_sph_vio', 
                  'post_fwd_sim_constraint_checker_input', 'inf_norm' ]

cond_success = None
for col in cols_criteria:
    if cond_success is None:
        cond_success = big_df[col] == 1
    else:
        cond_success = cond_success & (big_df[col] == 1)

# Add inf norm condition
cond_success = cond_success & (big_df['inf_norm'] <= 0.05)

print(big_df[cols_violation].mean())

print(big_df[cond_success][columns_of_interest])

print("Successes: ", big_df[cond_success].shape[0])

# print(big_df[['inf_norm'] + cols_criteria + ['scenario_name', 'average_state_percentage_violation', 'average_obs_sph_vio'] ])

# hard_scenarios = [sc for sc in big_df['scenario_name'].unique() if 'scenario_h' in sc]
# big_df = big_df[big_df['scenario_name'].isin(hard_scenarios)]
print(big_df[['inf_norm', 'average_state_percentage_violation', 
              'average_obs_sph_vio', 'post_fwd_sim_constraint_checker_input',
              'scenario_name']])

filt_df = big_df[ (big_df['average_state_percentage_violation'] == 0.0) & (big_df['average_obs_sph_vio'] == 0.0) ]

print(filt_df[['inf_norm', 'average_state_percentage_violation', 
              'average_obs_sph_vio', 'post_fwd_sim_constraint_checker_input',
              'scenario_name']])

# Compute number of successes for spheres
print("succ sphere: ", big_df[big_df['average_obs_sph_vio']==0].shape)

print( big_df.groupby('scenario_name').agg({'inf_norm': 'mean', 'average_state_percentage_violation': 'mean', 'average_obs_sph_vio': 'mean', 'post_fwd_sim_constraint_checker_input': 'mean'}) )

# Scenarios success
# scenarios_success_aghf = ['scenario_h_4_p7_from_aghf', 'scenario_h_3_p7_from_aghf',
#        'scenario_e_4_p7_from_aghf', 'scenario_h_7_p7_from_aghf',
#        'scenario_e_8_p7_from_aghf', 'scenario_e_7_p7_from_aghf',
#        'scenario_h_8_p7_from_aghf', 'scenario_h_10_p7_from_aghf']

# scenario_success_alig = ['scenario_h_3_p7_from_aghf', 'scenario_h_7_p7_from_aghf', 
#                   'scenario_h_8_p7_from_aghf', 'scenario_e_7_p7_from_aghf', 
#                   'scenario_e_8_p7_from_aghf', 'scenario_e_5_p7_from_aghf', 
#                   'scenario_h_4_p7_from_aghf']
scenarios_int = ['scenario_h_7_p7_from_aghf', 
                'scenario_h_4_p7_from_aghf', 
                'scenario_e_8_p7_from_aghf', 
                'scenario_h_8_p7_from_aghf',
                'scenario_e_7_p7_from_aghf',
                'scenario_h_3_p7_from_aghf']

df_int = big_df[big_df['scenario_name'].isin(scenarios_int)]
# ipdb.set_trace()
columns_of_interest = [
    "t_solve", 
    "inf_norm", 
    "best_u_sq_real", 
    "average_state_percentage_violation", 
    "average_obs_sph_vio", 
    "post_fwd_sim_constraint_checker_input",
    "average_state_percentage_violation"
]

# df_int['u_sq_real'] = (
#     df_int['u_sq_real']
#     .str.extract(r'\[\[([\d\.]+)\]\]')  # Extract the numeric value inside the brackets
#     .astype(float)                      # Convert the extracted string to float
# )
# Compute the min and standard deviation
mean_values = df_int[columns_of_interest].mean()
std_values = df_int[columns_of_interest].std()

ipdb.set_trace()

# Rename the indices dynamically for mean and standard deviation
mean_values.index = [f"mean_of_{col}" for col in mean_values.index]
std_values.index = [f"std_of_{col}" for col in std_values.index]

# Combine the results into a single DataFrame
# result = pd.DataFrame([mean_values, std_values]).T.reset_index()
# print(result)
print(mean_values)
print(std_values)


ipdb.set_trace()