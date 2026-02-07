import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import ipdb


def get_combo_str_combo_data_croco(df_croco, col_sel):
    """
    df_croco: pd.DataFrame: dataframe with the results from crocoddyl
    col_sel: str: column to select the best results from
    """
    unique_dt_croco = df_croco['dt'].unique()
    unique_weight_xf_croco = df_croco['weight_xf'].unique()
    combo_str_list = []
    combo_data_list = []
    for dt in unique_dt_croco:
        for weight_xf in unique_weight_xf_croco:
            combo_str = f"dt={dt}, \n weight_xf={weight_xf}"
            combo_str_list.append(combo_str)
            df_croco_dt_weight_xf = df_croco[(df_croco['dt'] == dt) & (df_croco['weight_xf'] == weight_xf)]
            combo_data_list.append(df_croco_dt_weight_xf[col_sel])
    return combo_data_list, combo_str_list

# def get_combos_aghf_min_u2_filter_t_solve(df_aghf, top_aghf, col_sel, max_time_solve):
#     # similar to get_combo_str_combo_data_aghf, but we will only consider the columns of 
#     # t_solve are at most max_time_solve
#     unique_p_aghf = df_aghf['p'].unique()

def get_combo_str_combo_data_aghf(df_aghf, top_aghf, col_sel):
    """
    df_aghf: pd.DataFrame: dataframe with the results from aghf
    top_aghf: int: number of best results to select
    col_sel: str: column to select the best results from
    """
    # Will output combo_data_t_solve, combo_data_u_sq_real, combo_str_list
    unique_p_aghf = df_aghf['p'].unique()
    unique_k_aghf = df_aghf['k'].unique()
    combo_str_list = []
    combo_data_t_solve = []
    combo_data_u_sq_real = []
    for p in unique_p_aghf:
        for k in unique_k_aghf:
            combo_str = f"p={p}, \n k={k}"
            df_aghf_p_k = df_aghf[(df_aghf['p'] == p) & (df_aghf['k'] == k)]
            if df_aghf_p_k.shape[0] == 0:
                continue
            else:
                # print(df_aghf_p_k.shape)
                combo_str_list.append(combo_str)
                combo_data_t_solve.append(df_aghf_p_k['t_solve'])
                combo_data_u_sq_real.append(df_aghf_p_k['u_sq_real'])
    
    # ipdb.set_trace()
    # filter down to get the best combo, the criterion will be minimum combo_data mean value, we will choose top 10
    filtered_combo_data_t_solve, filtered_combo_data_u_sq_real, filtered_combo_str_list = \
        [], [], []
    if col_sel == "t_solve":
        # use combo_data_t_solve to choose the best
        for _ in range(top_aghf):
            min_idx = np.argmin([np.mean(x) for x in combo_data_t_solve])
            filtered_combo_data_t_solve.append(combo_data_t_solve.pop(min_idx))
            filtered_combo_str_list.append(combo_str_list.pop(min_idx))
            filtered_combo_data_u_sq_real.append(combo_data_u_sq_real.pop(min_idx))
    elif col_sel == "u_sq_real":
        # use combo_data_u_sq_real to choose the best
        for _ in range(top_aghf):
            min_idx = np.argmin([np.mean(x) for x in combo_data_u_sq_real])
            filtered_combo_data_u_sq_real.append(combo_data_u_sq_real.pop(min_idx))
            filtered_combo_str_list.append(combo_str_list.pop(min_idx))
            filtered_combo_data_t_solve.append(combo_data_t_solve.pop(min_idx))
    else:
        raise ValueError(f"col_sel={col_sel} not recognized")
            
    return filtered_combo_data_t_solve, filtered_combo_data_u_sq_real, filtered_combo_str_list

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
    
    # add count to the curr_df by merging on ['p', 'k']
    curr_df = pd.merge(curr_df, df_temp, on=cols_groupby)

    # make sure that the merge didn't create new rows
    if curr_df.shape[0] != _df_aghf_N.shape[0]:
        raise(ValueError("Merge created new rows"))

    curr_df = curr_df.sort_values(by='the_count', ascending=False)
    max_count = curr_df['the_count'].max()

    # get p_values, k_values that correspond to the max count
    # parameter_to_values = {}
    # for col in cols_groupby:
    #     parameter_to_values[col] = curr_df[curr_df.the_count == max_count][col].tolist()

    cond_true_max_count = curr_df['the_count'] == max_count
    # ipdb.set_trace()

    # get the dataframe that has the p_values and k_values that correspond to the max count
    df_aghf_p_k = curr_df[cond_true_max_count].reset_index()

    

    # get the average of each parameter set across all the experiments
    df_aghf_p_k = df_aghf_p_k.groupby(cols_groupby).agg({col_sort: "mean"}).reset_index()

    # sort ascending by u_sq_real
    df_aghf_p_k = df_aghf_p_k.sort_values(by=col_sort, ascending=True)

    # get the best parameters for the cols_groupby in a dictionary
    best_parameters = {}
    for col in cols_groupby:
        best_parameters[col] = df_aghf_p_k[col].values[0]

    # ipdb.set_trace()
        
    
    # now we get the count by filtering by our best parameters
    curr_after = _df_aghf_N.copy()
    for param_name, param_value in best_parameters.items():
        curr_after = curr_after[curr_after[param_name] == param_value]

    # we do the same filtering in the original dataframe
    for param_name, param_value in best_parameters.items():
        curr_before = curr_before[curr_before[param_name] == param_value]
    
    # ipdb.set_trace()
    n_total = curr_before.shape[0]
    n_success = curr_after.shape[0]
    res_stat = {
        'n_total': n_total,
        'n_success': n_success,
        'pct': n_success / n_total,
    }
    # ipdb.set_trace()

    # merge res_stat and best_parameters into res
    res = {**best_parameters, **res_stat}
    # ipdb.set_trace()
    return res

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

# df_croco_N.groupby(['idx']).size()
# df_aghf_N.groupby(['trial_idx']).size()

ipdb.set_trace()


# The following finds the best parameters for a specific number of link
for ic_type in ic_types:
    for N in N_links:
        # filter by number of links
        df_croco_N = df_croco[df_croco['N'] == N]
        df_aghf_N = df_aghf[df_aghf['N'] == N]


        # filter by ic_type
        df_croco_N = df_croco_N[df_croco_N['ic_type'] == ic_type]
        if ic_type == "line":
            df_aghf_N = df_aghf_N[df_aghf_N['ic_type'].isnull()]
        else:
            df_aghf_N = df_aghf_N[df_aghf_N['ic_type'] == ic_type]

        df_aghf_before = df_aghf_N.copy()
        df_croco_before = df_croco_N.copy()

        # filter by TH_ABS_DIF
        for ii in range(N):
            df_croco_N = df_croco_N[np.abs(df_croco_N[f'abs_diff_q_{ii+1}']) < TH_ABS_DIF]
            df_croco_N = df_croco_N[np.abs(df_croco_N[f'abs_diff_qd_{ii+1}']) < TH_ABS_DIF]
            df_aghf_N = df_aghf_N[np.abs(df_aghf_N[f'abs_diff_q_{ii+1}']) < TH_ABS_DIF]
            df_aghf_N = df_aghf_N[np.abs(df_aghf_N[f'abs_diff_qd_{ii+1}']) < TH_ABS_DIF]

        # get best parameters: first we filter by successes, then sort by col_sort
        res_aghf_u_sq = get_best_parameters_aghf(df_aghf_before, df_aghf_N, col_sort="u_sq_real", cols_groupby=['p', 'k'])
        res_aghf_t_solve = get_best_parameters_aghf(df_aghf_before, df_aghf_N, col_sort="t_solve", cols_groupby=['p', 'k'])
        res_croco_u_sq = get_best_parameters_aghf(df_croco_before, df_croco_N, col_sort="u_sq_real", cols_groupby=['dt', 'weight_xf', 'p'])
        res_croco_t_solve = get_best_parameters_aghf(df_croco_before, df_croco_N, col_sort="t_solve", cols_groupby=['dt', 'weight_xf', 'p'])

        # we get success rates for the parameters
        print("N=", N, "ic_type=", ic_type)
        print("AGHF when sorting by u_sq: \n", res_aghf_u_sq)
        print("AGHF when sorting by t_solve: \n", res_aghf_t_solve)
        print("Croco when sorting by u_sq: \n", res_croco_u_sq)
        print("Croco when sorting by t_solve: \n", res_croco_t_solve)
        print("#"*120)        
         
        ipdb.set_trace()
        # filter to keep parameter combinations that have at least 10 rows

        # best_time_croco = df_croco_N['t_solve'].min()
        # max_time_aghf_filter = best_time_croco * PROD_FACTOR_TIME_AGHF
        # df_aghf_N_t_solve_filtered = df_aghf_N[df_aghf_N['t_solve'] < max_time_aghf_filter]

        # filtered_combo_data_t_solve, filtered_combo_data_u_sq_real, filtered_combo_str_list = \
        #     get_combo_str_combo_data_aghf(df_aghf_N, TOP_AGHF, COL_SORT)
        # data_t_solve_by_croco_t_solve, data_u_sq_by_croco_t_solve, combo_str_by_croco_t_solve = \
        #     get_combo_str_combo_data_aghf(df_aghf_N_t_solve_filtered, TOP_AGHF, COL_SORT)
        
        # ipdb.set_trace()
        # for col_data in COLS_BOXPLOT:
        #     fig, axs = plt.subplots(1, 3, figsize=(10, 5), sharey=True)
        #     fig.suptitle(f"N={N}, ic_type={ic_type}, DATA={col_data}")
        #     croco_combo_data_list, croco_combo_str_list = \
        #         get_combo_str_combo_data_croco(df_croco_N, col_data)
        #     axs[0].boxplot(croco_combo_data_list, labels=croco_combo_str_list)
        #     axs[0].set_title("Crocoddyl")
        #     plt.setp(axs[0].get_xticklabels(), rotation=45, ha="right", rotation_mode="anchor")

        #     if col_data == "t_solve":
        #         axs[1].boxplot(filtered_combo_data_t_solve, labels=filtered_combo_str_list)
        #         axs[2].boxplot(data_t_solve_by_croco_t_solve, labels=combo_str_by_croco_t_solve)
        #     elif col_data == "u_sq_real":
        #         axs[1].boxplot(filtered_combo_data_u_sq_real, labels=filtered_combo_str_list)
        #         axs[2].boxplot(data_u_sq_by_croco_t_solve, labels=combo_str_by_croco_t_solve)
        #     else:
        #         raise ValueError(f"col_data={col_data} not recognized")
        #     axs[1].set_title("AGHF")
        #     axs[2].set_title("AGHF filtered by Crocoddyl t_solve")
        #     plt.setp(axs[1].get_xticklabels(), rotation=45, ha="right", rotation_mode="anchor")
        #     plt.setp(axs[2].get_xticklabels(), rotation=45, ha="right", rotation_mode="anchor")
plt.show()
        
    