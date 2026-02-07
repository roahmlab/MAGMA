"""
For each sample where croco succeeds(both timeout and maximum absolute error) we choose 
the scenarios where AGHF had a cout< 1.
Then we filter croco with this and also aghf.
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import ipdb

def get_best_parameters_aghf(_df_aghf_before, _df_aghf_N, col_sort, cols_groupby=['p', 'k']):
    """
    _df_aghf_before: dataframe of aghf before applying the threshold of error in the states
    _df_aghf_N: dataframe of aghf after applying the threshold of error in the states
    col_sort: can be u_sq_real or t_solve

    """
    curr_before = _df_aghf_before.copy()
    curr_df = _df_aghf_N.copy()

    # for each parameter combination we get the number of succeses
    df_temp = pd.DataFrame(curr_df.groupby(cols_groupby).size()).reset_index()
    df_temp.columns = cols_groupby + ['the_count']
    
    # add count to the curr_df by merging on cols_groupby
    curr_df = pd.merge(curr_df, df_temp, on=cols_groupby)

    # make sure that the merge didn't create new rows
    if curr_df.shape[0] != _df_aghf_N.shape[0]:
        raise(ValueError("Merge created new rows"))

    # get the dataframe that has the (cols_groupby) values that correspond to the max count
    curr_df = curr_df.sort_values(by='the_count', ascending=False)
    max_count = curr_df['the_count'].max()
    cond_true_max_count = curr_df['the_count'] == max_count
    df_aghf_p_k = curr_df[cond_true_max_count].reset_index()

    # get the average of each parameter set across all the experiments
    df_aghf_p_k = df_aghf_p_k.groupby(cols_groupby).agg({col_sort: "mean"}).reset_index()

    # sort ascending by col_sort
    df_aghf_p_k = df_aghf_p_k.sort_values(by=col_sort, ascending=True)

    # get the best parameters for the cols_groupby in a dictionary
    best_parameters = {}
    for col in cols_groupby:
        best_parameters[col] = df_aghf_p_k[col].values[0]

    # now we get the count by filtering by our best parameters
    curr_after = _df_aghf_N.copy()
    for param_name, param_value in best_parameters.items():
        curr_after = curr_after[curr_after[param_name] == param_value]

    # we do the same filtering in the original dataframe
    for param_name, param_value in best_parameters.items():
        curr_before = curr_before[curr_before[param_name] == param_value]
    
    n_total = curr_before.shape[0]
    n_success = curr_after.shape[0]
    res_stat = {
        'n_total': n_total,
        'n_success': n_success,
        'pct': n_success / n_total,
    }

    # merge res_stat and best_parameters into res
    res = {**best_parameters, **res_stat}

    return res, curr_after.copy()

def get_best_df(res_dict, aghf_before, param_keys):
    # get the parameters dict
    param_dict = {the_key: res_dict[the_key] for the_key in param_keys}
    # filter the dataframe by the parameters dict
    best_df = aghf_before.copy()
    for param_name, param_value in param_dict.items():
        best_df = best_df[best_df[param_name] == param_value]
    return best_df

def filter_by_abs_diff(df, N_links, TH_ABS_DIF):
    """
    df: dataframe with the results of the experiments
    N_links: list of the number of links
    TH_ABS_DIF: threshold for the absolute difference in the states
    """
    curr_df = df.copy()
    for N in N_links:
        for ii in range(N):
            curr_df = curr_df[(np.abs(curr_df[f'abs_diff_q_{ii+1}']) < TH_ABS_DIF) | ( curr_df[f'abs_diff_q_{ii+1}'].isnull() )]
            curr_df = curr_df[(np.abs(curr_df[f'abs_diff_qd_{ii+1}']) < TH_ABS_DIF) | ( curr_df[f'abs_diff_qd_{ii+1}'].isnull() )]
    return curr_df

def get_best_parameters_per_N_trial_idx(base_df, col_sort="u_sq_real", cols_groupby=['p', 'k'], th_abs_dif=0.5):
    df_copy = base_df.copy()

    # filter by maximum absolute difference across all final states errors
    df = filter_by_abs_diff(df_copy, [1, 2, 3, 4, 5], TH_ABS_DIF)

    N_links = df['N'].unique().tolist()
    N_to_trial_idx = { N: df[df['N']==N]['trial_idx'].unique() for N in N_links}
    best_p = []
    best_k = []
    best_N = []
    best_trial_idx = []
    for N in N_links:
        for trial_idx in N_to_trial_idx[N]:
            curr_df = df[(df['N'] == N) & (df['trial_idx'] == trial_idx)]
            res, _ = get_best_parameters_aghf(curr_df, curr_df, col_sort, cols_groupby)
            best_p.append(res['p'])
            best_k.append(res['k'])
            best_N.append(N)
            best_trial_idx.append(trial_idx)

    # get the dataframe that corresponds to this parameters
    # ----- there might be a better way to do the following ------------ #
    all_dfs = []
    for p, k, N, trial_idx in zip(best_p, best_k, best_N, best_trial_idx):
        all_dfs.append( df[(df['p'] == p) & (df['k'] == k) & (df['N'] == N) & (df['trial_idx'] == trial_idx)] )
    # merge all the  dfs in curr_dfs
    # ipdb.set_trace()
    df_res = pd.concat(all_dfs, axis=0)
    # ------------------------------------------------------------------ #
    return best_p, best_k, df_res

FP_CROCO = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/data_1_5_csv/data_1_5_no_timeout.csv" # will change this with the other csv when it finishes running
FP_AGHF = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_1_5_multiple_scenarios_csv/result_1_5_corrected_with_fwd_sim.csv"

TH_ABS_DIF = 0.5 # This will enforce that all joint absolute difference error will be below TH_ABS_DIF
TH_COUT = 1.0

df_croco = pd.read_csv(FP_CROCO)
df_aghf = pd.read_csv(FP_AGHF)

# pd.set_option('display.max_rows', 500); df_croco_N.groupby(['p', 'weight_xf', 'dt']).size()
# N_links = sorted(df_croco['N'].unique().tolist())
# N_links = [1, 2, 3, 4, 5]
N_links = [1, 2, 3, 4, 5]
# ic_types = ['low_acc', 'line']
ic_types = ['low_acc']
# N_links = [1]
# ic_types = ["line"]
COLS_BOXPLOT = ["t_solve", "u_sq_real"]
TOP_AGHF = 10
COL_SORT = "u_sq_real"
PROD_FACTOR_TIME_AGHF = 10 # 100 means that we will allow aghf times that are at most 10 times the croco best time
TOTAL_CASES = 108 # 9 * 12 (k, p)
COLS_BOXPLOT = ["u_sq_real", "t_solve"]

def filter_by_N_and_idx(curr_df, N_values, idx_values):
    # ipdb.set_trace()
    df = curr_df.copy()
    all_dfs = []
    for N, idx in zip(N_values, idx_values):
        if 'idx' in df.columns:
            all_dfs.append( df[(df['N'] == N) & (df['idx'] == idx)] )
        elif 'trial_idx' in df.columns:
            all_dfs.append( df[(df['N'] == N) & (df['trial_idx'] == idx)] )
        else:
            raise(ValueError("The dataframe does not have idx or trial_idx"))
    # merge all the  dfs in curr_dfs
    df_res = pd.concat(all_dfs, axis=0).reset_index(drop=True)
    return df_res

for ic_type in ic_types:
    print("Processing ic_type: ", ic_type)
    
    # filter by ic_type
    curr_croco = df_croco[df_croco['ic_type'] == ic_type]
    if ic_type == "line":
        temp_aghf = df_aghf[df_aghf['ic_type'].isnull()]
    else:
        temp_aghf = df_aghf[df_aghf['ic_type'] == ic_type]
    
    croco_before = curr_croco.copy()
    aghf_before = temp_aghf.copy()

    # Filter aghf by cout and then maintain the same scenarios from croco
    aghf_before = aghf_before[aghf_before.best_norm_dps_values_ds < TH_COUT].reset_index(drop=True)
    pre_N_values_f1 = aghf_before['N'].values.tolist()
    # make a dictionary from N_value_f1 and trial_idx_values_f1. The key is value of N_values_f1
    # and the values are the values of trial_idx that correspond to that N
    N_to_trial_idx = { N: aghf_before[aghf_before['N']==N]['trial_idx'].unique().tolist() \
                        for N in pre_N_values_f1}
    N_values_f1 = []
    trial_idx_values_f1 = []
    for N, trial_indices in N_to_trial_idx.items():
        for trial_idx in trial_indices:
            N_values_f1.append(N)
            trial_idx_values_f1.append(trial_idx)


    croco_before = filter_by_N_and_idx(croco_before, N_values_f1, trial_idx_values_f1)

    curr_croco = filter_by_abs_diff(curr_croco, N_links, TH_ABS_DIF)
    # get best parameters: first we filter by successes, then sort by col_sort
    res_croco_u_sq, croco_df_u_sq = get_best_parameters_aghf(croco_before, curr_croco, col_sort="u_sq_real", cols_groupby=['dt', 'weight_xf', 'p'])   
    res_croco_t_solve, croco_df_t_solve = get_best_parameters_aghf(croco_before, curr_croco, col_sort="t_solve", cols_groupby=['dt', 'weight_xf', 'p'])

    best_croco_u_sq_df = get_best_df(res_croco_u_sq, croco_before, ['dt', 'weight_xf', 'p'])
    best_croco_u_sq_filtered = filter_by_abs_diff(best_croco_u_sq_df, N_links, TH_ABS_DIF).reset_index(drop=True)
    
    # we obtain croco's cases where it succeded
    N_filter = best_croco_u_sq_filtered['N'].tolist()
    idx_filter = best_croco_u_sq_filtered['idx'].tolist()

    # ----- there might be a better way to do the following ------------ #
    base_df_aghf = filter_by_N_and_idx(aghf_before, N_filter, idx_filter)
    croco_df_u_sq = filter_by_N_and_idx(croco_df_u_sq, N_filter, idx_filter)
    # base_df_aghf holds all the cases where croco succeded
    # ------------------------------------------------------------------ #
    best_ps, best_ks, df_aghf_best = get_best_parameters_per_N_trial_idx(base_df_aghf, col_sort="u_sq_real", cols_groupby=['p', 'k'], th_abs_dif=TH_ABS_DIF)

    print("df_aghf_best")
    print(df_aghf_best[['N', 'trial_idx', 'p', 'k', 'u_sq_real', 'abs_diff_q_1', 'abs_diff_q_2', 'abs_diff_q_3', 'abs_diff_q_4', 'abs_diff_q_5', 't_solve', 'best_norm_dps_values_ds',  ]])
    print("croco_df_u_sq")
    print(croco_df_u_sq[['N', 'idx', 'u_sq_real', 'weight_xf', 'dt', 'abs_diff_q_1', 'abs_diff_q_2', 'abs_diff_q_3', 'abs_diff_q_4', 'abs_diff_q_5', 't_solve']])

    for ii, col_data in enumerate(COLS_BOXPLOT):
        fig, axs = plt.subplots(1, 2, sharey=True)
        # make the two plots share the y-range


        df_aghf_best.boxplot(column=col_data, ax=axs[0])
        croco_df_u_sq.boxplot(column=col_data, by=['dt', 'weight_xf', 'p'], ax=axs[1])

        # add title to figure
        axs[0].set_title(f"AGHF {col_data} when sorting by u_sq")
        axs[1].set_title(f"Croco {col_data} when sorting by u_sq")
        fig.suptitle("aghf cheating, croco 1 param set", fontsize=12)
        axs[0].set_ylabel(col_data)

    # get the outliers from the AGHF data by column u_sq_real
    q1 = df_aghf_best['u_sq_real'].quantile(0.25)
    q3 = df_aghf_best['u_sq_real'].quantile(0.75)
    iqr = q3 - q1
    lower_bound = 0
    # upper_bound =  q3 
    upper_bound = q3 + 1.5 * iqr
    # upper_bound = 400

    # get aghf without outliers
    df_aghf_best_wo_outliers = df_aghf_best[(df_aghf_best['u_sq_real'] >= lower_bound) & (df_aghf_best['u_sq_real'] <= upper_bound)]

    # get croco df from croco_df_u_sq  without the cases that we removed from aghf because they were outliers
    keep_N = df_aghf_best_wo_outliers.N.tolist()
    keep_idx = df_aghf_best_wo_outliers.trial_idx.tolist()
    croco_dfs = []
    for N, idx in zip(keep_N, keep_idx):
        croco_dfs.append( croco_df_u_sq[(croco_df_u_sq['N'] == N) & (croco_df_u_sq['idx'] == idx)].copy() )
    df_croco_best_wo_outliers = pd.concat(croco_dfs, axis=0)
    

    # ipdb.set_trace()

    print("df_aghf_best_wo_outliers")
    print(df_aghf_best_wo_outliers[['N','trial_idx', 'p', 'k',  'u_sq_real', 'abs_diff_q_1', 'abs_diff_q_2', 'abs_diff_q_3', 'abs_diff_q_4', 'abs_diff_q_5', 't_solve', 'best_norm_dps_values_ds',  ]])
    print("df_croco_best_wo_outliers")
    print(df_croco_best_wo_outliers[['N', 'idx', 'weight_xf', 'dt', 'u_sq_real',  'abs_diff_q_1', 'abs_diff_q_2', 'abs_diff_q_3', 'abs_diff_q_4', 'abs_diff_q_5', 't_solve']])

    for ii, col_data in enumerate(COLS_BOXPLOT):
        fig, axs = plt.subplots(1, 2, sharey=True)
        # make the two plots share the y-range


        df_aghf_best_wo_outliers.boxplot(column=col_data, ax=axs[0])
        df_croco_best_wo_outliers.boxplot(column=col_data, by=['dt', 'weight_xf', 'p'], ax=axs[1])

        # add title to figure
        axs[0].set_title(f"AGHF {col_data} when sorting by u_sq")
        axs[1].set_title(f"Croco {col_data} when sorting by u_sq")
        fig.suptitle("Removing outliers: aghf cheating, croco 1 param set", fontsize=12)
        axs[0].set_ylabel(col_data)

        # axs[ii].set_title(f"AGHF {col_data} when sorting by u_sq")
        # axs[ii].set_ylabel(col_data)
        # axs[ii].set_xlabel("Parameter set (p, k)")   
    ipdb.set_trace()
    plt.show()