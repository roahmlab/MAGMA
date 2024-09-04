"""
Functions to compare the results of crocoddyl and AGHF
"""

import numpy as np
import pandas as pd
import ipdb
import matplotlib.pyplot as plt
import os

def get_best_pset(gr_df, cols_sort, ascending, top_k, pset_keys):
    """
    Selects the top k rows from a dataframe after sorting it based on specified columns.

    Args:
        gr_df (pd.DataFrame): The dataframe to be sorted and filtered.
        cols_sort (list of str): The columns to sort the dataframe by.
        ascending (bool or list of bool): Sort order for each column. True for ascending, False for descending.
        top_k (int): The number of top rows to select after sorting.
        pset_keys (list of str): The keys to include in the resulting dictionaries.

    Returns:
        list of dict: A list of dictionaries containing the top k rows with specified keys.
    """
    res = []
    gr_sorted = gr_df.sort_values(by=cols_sort, ascending=ascending)
    for ii in range(top_k):
        res.append({k: gr_sorted[k].iloc[ii] for k in pset_keys})
    return res

def make_boxplot(base_df, best_pset_list, cols_plot, pset_keys, sup_title_str, u_max, t_max):
    """
    Creates boxplots for specified columns of a filtered dataframe, with custom y-axis limits.

    Args:
        base_df (pd.DataFrame): The base dataframe to filter and plot.
        best_pset_list (list of dict): The list of best parameter sets to filter the dataframe.
        cols_plot (list of str): The columns to create boxplots for.
        pset_keys (str): The keys to group the boxplots by.
        sup_title_str (str): The overall title for the figure.
        u_max (float): The maximum value for the first y-axis.
        t_max (float): The maximum value for the second y-axis.

    Returns:
        None
    """
    filt_df = filter_df(base_df, best_pset_list)
    fig, axes = plt.subplots(nrows=1, ncols=len(cols_plot), figsize=(20, 5))
    for ii, (ax, col) in enumerate(zip(axes, cols_plot)):
        filt_df.boxplot(column=col, by=pset_keys, ax=ax)
        ax.tick_params(axis='x', rotation=45)  # Rotate x-axis labels
        if ii == 0:
            ax.set_ylim(0, u_max + 2.5 * u_max)
        elif ii == 1:
            ax.set_ylim(0, t_max + 2.5 * t_max)

    plt.tight_layout()
    plt.suptitle(sup_title_str)

def filter_df(in_df, list_dict):
    """
    Filters in_df based on the conditions in list_dict. Any of the conditions has to be satisfied.

    Parameters:
    - in_df (pd.DataFrame): The input DataFrame to be filtered.
    - list_dict (list of dict): A list of dictionaries, where each dictionary contains conditions.

    Returns:
    - pd.DataFrame: The filtered DataFrame.
    """
    # Start with a False condition to combine others with OR logic
    combined_condition = pd.Series([False] * len(in_df))
    
    for conditions in list_dict:
        # Start with a True condition for AND logic within this dictionary
        condition = pd.Series([True] * len(in_df))
        
        for col, value in conditions.items():
            condition &= (in_df[col] == value)
        
        # Combine with the existing combined_condition using OR logic
        combined_condition |= condition
    
    # Filter the DataFrame based on the combined condition
    res_df = in_df[combined_condition]
    
    return res_df


# For the new code for scatter plots

def pre_process_dicts(fps):
    """
    This assumes that the dfs have the exact same column
    """
    df_list = []
    for ic_name, fp_csv in fps.items():
        curr_df = pd.read_csv(fp_csv)
        curr_df['ic_name'] = ic_name
        df_list.append( curr_df.copy() )
    return pd.concat(df_list)

def pre_process_list(fps):
    df_list = []
    for fp, ic_name, N in fps:
        curr_df = pd.read_csv(fp)
        curr_df['ic_name'] = ic_name
        curr_df['N'] = N
        df_list.append( curr_df.copy() )
    return pd.concat( df_list )

def pre_process_fps(fps):
    if isinstance(fps, dict):
        df = pre_process_dicts(fps)
    elif isinstance(fps, list):
        df = pre_process_list(fps)
    elif fps is None:
        df = None
    else:
        raise("Unhandled type for fps")
    return df

def filter_df_th_top_sort(df, th_val, top_k, sort_col, N, max_t_solve, max_u2, kp_list, kv_list, filter_collision, scenario_name=None):
    # Does not modify the input

    if df is not None:
        curr_df = df.copy()
        
        # NOt the best way to handle this
        if 'inf_norm' not in curr_df:
            return None

        if scenario_name is not None:
            curr_df = curr_df[curr_df['scenario_name'] == scenario_name]
        

        curr_df = curr_df[curr_df['inf_norm'] != '']
        curr_df['t_solve'] = curr_df['t_solve'].astype(float)

        if filter_collision:
            # ipdb.set_trace()
            # if type( curr_df['obs_check'].iloc[0] ) == str:
            curr_df = curr_df[curr_df['obs_check'] == '1']
            # else:
            #     curr_df = curr_df[curr_df['obs_check'] == 1]

        if 'kp' in curr_df:
            curr_df['kp'] = curr_df['kp'].astype(float)
            curr_df['kv'] = curr_df['kv'].astype(float)

            curr_df = curr_df[curr_df['kp'].isin(kp_list)]
            curr_df = curr_df[curr_df['kv'].isin(kv_list)]


        # fix u2 for aligator and croco
        if "u_sq_real" in curr_df:
            # ipdb.set_trace()
            curr_df["u_sq_real"] = curr_df["u_sq_real"].map(lambda x: str(x)[2:-2] )
            curr_df = curr_df[curr_df['u_sq_real'] != '']
            curr_df['u_sq_real'] = curr_df['u_sq_real'].astype(float)
        else:
            curr_df['best_u_sq_real'] = curr_df['best_u_sq_real'].astype(float)

        curr_df = curr_df[curr_df["N"] == N]
        curr_df = curr_df[curr_df['inf_norm'] < th_val]

        u2_col_name = get_u2_col(curr_df)

        curr_df = curr_df[curr_df['t_solve'] < max_t_solve]
        curr_df = curr_df[curr_df[u2_col_name].astype(float) < max_u2]


        if sort_col == "t_solve":
            curr_df = curr_df.sort_values(by=sort_col, ascending=True)
        elif sort_col == "u2":
            curr_df = curr_df.sort_values(by=u2_col_name, ascending=True)

        curr_df = curr_df.head(top_k)

        return curr_df
    else:
        return None

def count_not_none(the_iterable):
    count = 0
    for v in the_iterable:
        if v is not None:
            count += 1
    return count

def get_u2_col(df):
    possible_vals = ["best_u_sq_real", "u_sq_real"]
    for val in possible_vals:
        if val in df:
            return val

def run_all(fps_aghf, fps_aligator, fps_croco, th_val, top_k, sort_col, N_list, exp_title, fp_folder_store,
            max_t_solve, max_u2, kp_list, kv_list, filter_collision=False, ylog=False, xlog=False, scenario_name=None):
    """"
    Generates a scatter plot and 3 tables with the best results for the
    three methods. 

    Inputs:
    ------
    fps_aghf: List[str]: points to a csv
    fps_aligator: List[str]
    fps_croco: List[str]
    th_val: float : inf norm threshold of the BC
    top_k: number of successes to consider
    sort_col: value that will be used to rank results from best to worst
    """

    df_aghf = pre_process_fps(fps_aghf)
    # remove trivial results
    df_aghf = df_aghf[df_aghf['best_s'] != 0]

    df_croco = pre_process_fps(fps_croco)
    df_alig = pre_process_fps(fps_aligator)

    if 'obs_check' in df_aghf:
        df_aghf['obs_check'] = df_aghf['obs_check'].astype(str)
        df_croco['obs_check'] = df_croco['obs_check'].astype(str)
        df_alig['obs_check'] = df_alig['obs_check'].astype(str)

    if scenario_name == "scenario_10":
        ipdb.set_trace()

    for N in N_list:
        # apply filter, sorting and top
        top_aghf = filter_df_th_top_sort(df_aghf, th_val, top_k, sort_col, N, max_t_solve, max_u2, kp_list, kv_list, filter_collision, scenario_name)
        top_croco = filter_df_th_top_sort(df_croco, th_val, top_k, sort_col, N, max_t_solve, max_u2, kp_list, kv_list, filter_collision, scenario_name)
        top_alig = filter_df_th_top_sort(df_alig, th_val, top_k, sort_col, N, max_t_solve, max_u2, kp_list, kv_list, filter_collision, scenario_name)

        data = {
            "aghf": (top_aghf, "best_u_sq_real"),
            "croco": (top_croco, "u_sq_real"),
            "alig": (top_alig, "u_sq_real"),
        }
        
        method_to_color = {
            "aghf": "#1C7709",
            "croco": "#FFA719",
            "alig": "#D3168A",
        }
        # fig, axs = plt.subplots( nrows=1, ncols=3, sharex=True, sharey=True)
        # fig, axs = plt.subplots( nrows=1, ncols=3)
        fig, ax = plt.subplots( nrows=1, ncols=1)

        fig.set_size_inches(9.5, 5.5)
        fig.supxlabel('u^2 fwd sim')
        fig.supylabel('t_solve[s]')
        fig.suptitle(f"{exp_title}, N={N}, th_val={th_val}, sort_col={sort_col}")

        # for ii, (method_name, vals) in enumerate(data.items()):
        #     curr_df = vals[0]
        #     u2_name = vals[1]
        #     if curr_df is not None:
        #         axs[ii].scatter( curr_df[u2_name], curr_df["t_solve"], c=curr_df['inf_norm'], cmap='copper', label=method_name )
            
        #     axs[ii].legend()
        #     axs[ii].set_xticks(axs[ii].get_xticks(), axs[ii].get_xticklabels(), rotation=45, ha='right')
        #     axs[ii].grid()
        
        max_u = 0
        min_u = np.inf

        max_t = 0
        min_t = np.inf

        for ii, (method_name, vals) in enumerate(data.items()):
            curr_df = vals[0]
            u2_name = vals[1]
            # if method_name == "alig":
                # ipdb.set_trace()
            if curr_df is not None:
                print("N: ", N)
                print("#"*100)
                ax.scatter( curr_df[u2_name], curr_df["t_solve"], c=method_to_color[method_name], label=method_name )

                    
                # ipdb.set_trace()
                if curr_df.shape[0] > 0:
                    max_u = max( curr_df[u2_name].max(), max_u)
                    min_u = min( curr_df[u2_name].min(), min_u)

                    max_t = max( curr_df['t_solve'].max(), max_t)
                    min_t = min( curr_df['t_solve'].min(), min_t)

                print("method name: ", method_name)
                if method_name == "aghf":
                    if filter_collision:
                        print(curr_df[["best_s", "k", "p", "t_solve", "best_u_sq", "N", "ic_name", "k_cons", "c_cons", "scenario_name"]])
                    else:
                        print(curr_df[["best_s", "k", "p", "t_solve", "best_u_sq", "N", "ic_name", "scenario_name"]])
                        # ipdb.set_trace()
                elif method_name == "croco":
                    print(curr_df[["dt_croco", "t_solve", "u_sq_real", "N", "ic_name", "scenario_name"]])
                elif method_name == "alig":
                    print(curr_df[["dt_alig", "t_solve", "u_sq_real", "N", "ic_name", "scenario_name"]])
                print("#"*100)

        ax.legend()
        ax.grid()
        # ax.set_xticks(ax.get_xticks(), ax.get_xticklabels(), rotation=45, ha='right')
        if (N == 5) or xlog:
            ax.set_xscale('log')
            # ticks = np.logspace(np.floor(np.log10(min_u)), np.ceil(np.log10(max_u)), num=15)

        # Force specific ticks on the x-axis (choose appropriate values for your data)
        # 
        ticks = np.linspace(np.floor(min_u), np.ceil(max_u), num=15)
        ax.set_xticks(ticks)
        ax.set_xticklabels([f'{tick:.2f}' for tick in ticks], rotation=45, ha='right')

        ax.get_xaxis().set_major_formatter(plt.ScalarFormatter())  # Use scalar formatter for the ticks

        if ylog:
            ax.set_yscale('log')
            y_ticks = np.logspace(np.floor(np.log10(min_t)), np.ceil(np.log10(max_t)), num=15)
            ax.set_yticks(y_ticks)
            ax.set_yticklabels([f'{tick:.2f}' for tick in y_ticks])
            # ipdb.set_trace()

        fn = f"{exp_title}-N={N}-th_val={th_val}.pdf"
        fp = os.path.join(fp_folder_store, fn)
        plt.tight_layout()
        plt.savefig(fp, format="pdf")

