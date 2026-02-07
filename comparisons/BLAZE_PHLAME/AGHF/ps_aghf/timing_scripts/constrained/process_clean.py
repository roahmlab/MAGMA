import pandas as pd
from enum import Enum
import os

# base_storage = "/mnt/ws-frb/projects/PHLAME/post_RSS_exp3_p1_p2_gs_scaling=2.0_A"
base_storage = "/mnt/ws-frb/projects/PHLAME/post_RSS_exp3_p1_p2_gs_scaling=1.0_A"
# base_storage = "/mnt/ws-frb/projects/PHLAME/post_RSS_exp3_p1_p2_gs_scaling=2.0_aug_1st"


FN_FOLDER = f"post_rss_kinova_timing_exp3_fine_grid_smaller_grid_csv"
FP_FOLDER_STORE = os.path.join(base_storage, FN_FOLDER)
FN_FWD = "result_post_rss_kinova_timing_exp3_fine_grid_smaller_grid_fwd_success.csv"
FOLDER_PATH = os.path.join(FP_FOLDER_STORE, FN_FWD)

df = pd.read_csv(FOLDER_PATH)

# breakpoint()

PAPER_PARAMETER = (df["p"] == 12) & (df["k"] == 1e4) & (df["k_ph1"] == 1e4) & (df["c_cons_obs_ph1"] == 200) & (df["k_cons_obs_ph1"] == 1e5) & (df["c_cons_state_ph2"] == 200) & (df["k_cons_state_ph2"] == 1e4)
SUCCESS_CRITERIA = (df["number_box_obs_vio"] == 0.0) & (df["average_state_percentage_violation"] <= 0.05)
PAPER_SCENARIO = (df["scenario_name"] == "scene_002") | (df["scenario_name"] == "scene_004") | (df["scenario_name"] == "scene_016") | (df["scenario_name"] == "scene_020") | (df["scenario_name"] == "scene_021")
PSET_PIN = ['p', 'k', 'k_ph1', 'c_cons_obs_ph1', 'k_cons_obs_ph1', 'c_cons_state_ph2', 'k_cons_state_ph2']
# additional_columns = ['t_solve', 'scenario_name', 'pct_decrease_act_func', "number_box_obs_vio", 'average_state_percentage_violation', 'post_fwd_sim_constraint_checker_input']

# additional_columns = ['t_solve', 'scenario_name', 'pct_decrease_act_func', "number_box_obs_vio", 'average_state_percentage_violation', 'post_fwd_sim_constraint_checker_input', 'post_ph2_constraint_checker_boxes', 'post_ph2_constraint_checker_state', 'post_ph2_constraint_checker_input']
# additional_columns = ['s_truncate_ph1', 's_truncate_ph2','t_solve', 'scenario_name', 'pct_decrease_act_func', 'pct_decrease_act_func_with_barrier', 'inf_norm', 'best_vel_dif', 'post_ph2_constraint_checker_state', 'post_ph2_constraint_checker_input', 'post_ph2_constraint_checker_boxes', 'post_ph2_max_obs_sph_vio', 'post_ph2_number_obs_sph_vio', 'post_ph2_average_obs_sph_vio', 'post_ph2_max_box_obs_vio', 'post_ph2_number_box_obs_vio', 'post_ph2_average_box_obs_vio', 
#                       'post_ph2_max_state_vio_percentage', 'post_ph2_number_state_vio', 'post_ph2_average_state_vio_percentage', 'post_ph2_max_input_vio_percentage', 'post_ph2_number_input_vio', 'post_ph2_average_input_vio_percentage']

# additional_columns = ['t_solve', 'scenario_name', 'pct_decrease_act_func', 'inf_norm', 'best_vel_dif', 'post_ph2_constraint_checker_state', 'post_ph2_constraint_checker_input', 'post_ph2_constraint_checker_boxes', 'post_ph2_max_obs_sph_vio', 'post_ph2_number_obs_sph_vio', 'post_ph2_average_obs_sph_vio', 'post_ph2_max_box_obs_vio', 'post_ph2_number_box_obs_vio', 'post_ph2_average_box_obs_vio', 
#                       'post_ph2_max_state_vio_percentage', 'post_ph2_number_state_vio', 'post_ph2_average_state_vio_percentage', 'post_ph2_max_input_vio_percentage', 'post_ph2_number_input_vio', 'post_ph2_average_input_vio_percentage', "number_box_obs_vio", 'average_state_percentage_violation', 'post_fwd_sim_constraint_checker_input']

additional_columns = ['s_truncate_ph1', 's_truncate_ph2', 't_solve_ph1', 't_solve_ph2', 't_solve', 'scenario_name', 'action_functional_ini', 
                       'action_functional_with_barrier_ini', 'action_functional_with_barrier_best_s',  
                         'post_ph2_constraint_checker_state', 'post_ph2_max_state_vio_percentage', 'post_ph2_number_state_vio', 'post_ph2_average_state_vio_percentage','post_ph2_constraint_checker_input', 'post_ph2_constraint_checker_boxes', 'post_ph2_max_box_obs_vio', 
                         'ph2_truncate_s', 'pct_decrease_act_func_with_barrier', 'post_fwd_sim_constraint_checker_state', 'post_fwd_sim_constraint_checker_input', 
                             'max_box_obs_vio', 'number_box_obs_vio', 
                             'average_box_obs_vio', 'max_state_percentage_violation', 'number_state_percentage_violation', 'average_state_percentage_violation', 'post_fwd_max_input_vio_percentage',
                               'post_fwd_number_input_vio', 'post_fwd_average_input_vio_percentage']

desired_columns = PSET_PIN + additional_columns

df = df[desired_columns]

pd.set_option('display.max_columns', None)
df_paper = df[PAPER_PARAMETER]
# breakpoint()


def verify_validity():
    df_paper = df[PAPER_PARAMETER]
    df_paper_success = df_paper[SUCCESS_CRITERIA].sort_values(by="scenario_name")
    print(df_paper_success)

class Metric(Enum):
    SOLVE_TIME = 0
    PERCENT_VIO = 1
    PERCENT_DEC = 2

metric_list = ["t_solve", "average_state_percentage_violation", "pct_decrease_act_func_with_barrier"]

def count_success(group):
    return (group["number_box_obs_vio"] == 0.0) & (group["average_state_percentage_violation"] <= 0.00) & (group['post_fwd_sim_constraint_checker_input'] == 1)
    # return (group["number_box_obs_vio"] == 0.0) & (group["average_state_percentage_violation"] <= 0.05) & (group["pct_decrease_act_func"] >= 0.1)
    # return (group['post_ph2_constraint_checker_boxes'] == 1) & (group['post_ph2_constraint_checker_state'] == 1) & (group['post_ph2_constraint_checker_input'] == 1)

# def count_success_beta(group):
#     return (group["number_box_obs_vio"] == 0.0) & (group["average_state_percentage_violation"] <= 0.01) & (group['post_fwd_sim_constraint_checker_input'] == 1)

def filter_with_index(df_in, idx):
    df_filtered = df_in
    for param, value in zip(PSET_PIN, idx):
        df_filtered = df_filtered[df_filtered[param] == value]
    df_filtered.sort_values(by="scenario_name")
    return df_filtered

def compute_value(df_in, metric):
    # return df_in[metric_list[metric.value]].mean()
    return df_in.shape[0]

def filter_success(df_in):
    # return df_in[(df_in["number_box_obs_vio"] == 0.00) & (df_in["average_state_percentage_violation"] <= 0.05) & (df_in['post_fwd_sim_constraint_checker_input'] == 1)]
    return df_in[(df_in["number_box_obs_vio"] == 0.0) & (df_in["average_state_percentage_violation"] <= 0.00) & (df_in['post_fwd_sim_constraint_checker_input'] == 1)]

    # return df_in[(df_in['post_ph2_constraint_checker_boxes'] == 1) & (df_in["post_ph2_constraint_checker_state"] == 1) & (df_in["post_ph2_constraint_checker_input"] == 1)]


# filter intake a dataframe and a metric, it filter through the dataframe and 
# return the best parameter set according to the given metric, 
# the return value would be in the form of a index tuple
def filter(df_in, metric):
    # groups is a groupby object
    groups = df_in.groupby(PSET_PIN)
    success_counts = groups.apply(lambda group: count_success(group).sum()).sort_values(ascending=False)
    # sucess_indices = success_counts[success_counts == success_counts.max].index
    # select those parameter sets that success more than five scenarios
    sucess_indices = success_counts[success_counts >= 4].index
    # min_value = float('inf')
    # for idx in sucess_indices:
    #     curr_df = filter_with_index(df_in, idx)
    #     curr_df = filter_success(curr_df)
    #     curr_value = compute_value(curr_df, metric)
    #     if curr_value < min_value:
    #         min_value = curr_value
    #         best_idx = idx
    max_value = -float('inf')
    for idx in sucess_indices:
        # breakpoint()
        # curr_df = filter_with_index(df_in, idx)
        curr_df = idx_to_df(df, idx)
        curr_df_filtered = filter_success(curr_df)
        curr_value = compute_value(curr_df_filtered, metric)
        if curr_value > max_value:
            max_value = curr_value
            best_idx = idx

    return best_idx

def idx_to_df(df_in, idx):
    groups = df_in.groupby(PSET_PIN)
    return groups.get_group(idx).sort_values(by="scenario_name")



best_idx = filter(df, Metric.PERCENT_DEC)
best_df = idx_to_df(df, best_idx)

# print(filter_success(best_df))
print(best_df)
best_df_filtered = filter_success(best_df)
breakpoint()
# print(best_df)
# print(count_success(best_df).sum())
