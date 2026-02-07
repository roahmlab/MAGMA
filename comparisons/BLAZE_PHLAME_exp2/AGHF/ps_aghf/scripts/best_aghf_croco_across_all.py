# Find the best parameters for AGHF and Croco across all the scenarios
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

FP_CROCO = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/data_1_5_csv/data_1_5_no_timeout.csv" # will change this with the other csv when it finishes running
FP_AGHF = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_1_5_multiple_scenarios_csv/result_1_5_corrected_with_fwd_sim.csv"

TH_ABS_DIF = 0.5 # This will enforce that all joint absolute difference error will be below TH_ABS_DIF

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

# df_croco_N.groupby(['idx']).size()
# df_aghf_N.groupby(['trial_idx']).size()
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

    # filter by TH_ABS_DIF on crocoddyl
    curr_croco = filter_by_abs_diff(curr_croco, N_links, TH_ABS_DIF)

    # get best parameters: first we filter by successes, then sort by col_sort
    res_croco_u_sq, croco_df_u_sq = get_best_parameters_aghf(croco_before, curr_croco, col_sort="u_sq_real", cols_groupby=['dt', 'weight_xf', 'p'])
    res_croco_t_solve, croco_df_t_solve = get_best_parameters_aghf(croco_before, curr_croco, col_sort="t_solve", cols_groupby=['dt', 'weight_xf', 'p'])

    best_croco_u_sq_df = get_best_df(res_croco_u_sq, croco_before, ['dt', 'weight_xf', 'p'])
    best_croco_u_sq_filtered = filter_by_abs_diff(best_croco_u_sq_df, N_links, TH_ABS_DIF).reset_index(drop=True)
    
    N_filter = best_croco_u_sq_filtered['N'].tolist()
    idx_filter = best_croco_u_sq_filtered['idx'].tolist()

    # ----- there might be a better way to do the following ------------ #
    base_dfs = []
    for N, idx in zip(N_filter, idx_filter):
        base_dfs.append( aghf_before[(aghf_before['N'] == N) & (aghf_before['trial_idx'] == idx)].copy() )
    # merge all the  dfs in curr_dfs
    base_df_aghf = pd.concat(base_dfs, axis=0)
    # ------------------------------------------------------------------ #

    curr_aghf = filter_by_abs_diff(base_df_aghf, N_links, TH_ABS_DIF)
    res_aghf_u_sq, aghf_df_u_sq = get_best_parameters_aghf(aghf_before, curr_aghf, col_sort="u_sq_real", cols_groupby=['p', 'k'])
    res_aghf_t_solve, aghf_df_t_solve = get_best_parameters_aghf(aghf_before, curr_aghf, col_sort="t_solve", cols_groupby=['p', 'k'])
    
    # we get success rates for the parameters
    print("AGHF when sorting by u_sq: \n", res_aghf_u_sq)
    print("AGHF when sorting by t_solve: \n", res_aghf_t_solve)
    print("Croco when sorting by u_sq: \n", res_croco_u_sq)
    print("Croco when sorting by t_solve: \n", res_croco_t_solve)
    print("#"*120)

    # get best dfs
    # aghf_df_u_sq, croco_df_u_sq
    for ii, col_data in enumerate(COLS_BOXPLOT):
        fig, axs = plt.subplots(1, 2, sharey=True)
        # make the two plots share the y-range

    
        aghf_df_u_sq.boxplot(column=col_data, by=['p', 'k'], ax=axs[0])
        croco_df_u_sq.boxplot(column=col_data, by=['dt', 'weight_xf', 'p'], ax=axs[1])

        # add title to figure
        axs[0].set_title(f"AGHF {col_data} when sorting by u_sq")
        axs[1].set_title(f"Croco {col_data} when sorting by u_sq")
        fig.suptitle("", fontsize=16)
        axs[0].set_ylabel(col_data)

        # axs[ii].set_title(f"AGHF {col_data} when sorting by u_sq")
        # axs[ii].set_ylabel(col_data)
        # axs[ii].set_xlabel("Parameter set (p, k)")
    plt.show()


    # # make a boxplot for the best parameters
    # best_aghf_u_sq_df = get_best_df(res_aghf_u_sq, aghf_before, ['p', 'k'])
    # fig, axs = plt.subplots(1, 2)
    # for ii, col_data in enumerate(COLS_BOXPLOT):
    #     best_aghf_u_sq_df.boxplot(column=col_data, by=['p', 'k'], ax=axs[ii])
    #     axs[ii].set_title(f"AGHF {col_data} when sorting by u_sq")
    #     axs[ii].set_ylabel(col_data)
    #     axs[ii].set_xlabel("Parameter set (p, k)")
    
    # # the same but for the best parameters when sorting by t_solve
    # best_aghf_t_solve_df = get_best_df(res_aghf_t_solve, aghf_before, ['p', 'k'])
    # fig, axs = plt.subplots(1, 2)
    # for ii, col_data in enumerate(COLS_BOXPLOT):
    #     best_aghf_t_solve_df.boxplot(column=col_data, by=['p', 'k'], ax=axs[ii])
    #     axs[ii].set_title(f"AGHF {col_data} when sorting by t_solve")
    #     axs[ii].set_ylabel(col_data)
    #     axs[ii].set_xlabel("Parameter set (p, k)")

    # best_croco_u_sq_df = get_best_df(res_croco_u_sq, croco_before, ['dt', 'weight_xf', 'p'])
    # fig, axs = plt.subplots(1, 2)
    # for ii, col_data in enumerate(COLS_BOXPLOT):
    #     best_croco_u_sq_df.boxplot(column=col_data, by=['dt', 'weight_xf', 'p'], ax=axs[ii])
    #     axs[ii].set_title(f"Croco {col_data} when sorting by u_sq")
    #     axs[ii].set_ylabel(col_data)
    #     axs[ii].set_xlabel("Parameter set (dt, weight_xf, p)")

    # # the same but for the best parameters when sorting by t_solve
    # best_croco_t_solve_df = get_best_df(res_croco_t_solve, croco_before, ['dt', 'weight_xf', 'p'])
    # fig, axs = plt.subplots(1, 2)
    # for ii, col_data in enumerate(COLS_BOXPLOT):
    #     best_croco_t_solve_df.boxplot(column=col_data, by=['dt', 'weight_xf', 'p'], ax=axs[ii])
    #     axs[ii].set_title(f"Croco {col_data} when sorting by t_solve")
    #     axs[ii].set_ylabel(col_data)
    #     axs[ii].set_xlabel("Parameter set (dt, weight_xf, p)")


# ipdb.set_trace()