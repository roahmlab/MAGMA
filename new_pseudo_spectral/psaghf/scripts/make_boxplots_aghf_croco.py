import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import ipdb

FP_CROCO = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/data_1_5_csv/data_1_5_no_timeout.csv" # will change this with the other csv when it finishes running
FP_AGHF = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/data_1_5_multiple_scenarios_csv/result_1_5_corrected_with_fwd_sim.csv"

TH_ABS_DIF = 0.1 # This will enforce that all joint absolute difference error will be below TH_ABS_DIF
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

df_croco = pd.read_csv(FP_CROCO)
df_aghf = pd.read_csv(FP_AGHF)

# N_links = sorted(df_croco['N'].unique().tolist())
N_links = [1]
# ic_types = ['low_acc', 'line']
ic_types = ['line']
# N_links = [1]
# ic_types = ["line"]
COLS_BOXPLOT = ["t_solve", "u_sq_real"]
TOP_AGHF = 10
COL_SORT = "u_sq_real"
PROD_FACTOR_TIME_AGHF = 100 # 100 means that we will allow aghf times that are at most 10 times the croco best time

for ic_type in ic_types:
    for N in N_links:
        # filter by number of links
        df_croco_N = df_croco[df_croco['N'] == N]
        df_aghf_N = df_aghf[df_aghf['N'] == N]

        # filter by TH_ABS_DIF
        for ii in range(N):
            df_croco_N = df_croco_N[np.abs(df_croco_N[f'abs_diff_q_{ii+1}']) < TH_ABS_DIF]
            df_croco_N = df_croco_N[np.abs(df_croco_N[f'abs_diff_qd_{ii+1}']) < TH_ABS_DIF]
            df_aghf_N = df_aghf_N[np.abs(df_aghf_N[f'abs_diff_q_{ii+1}']) < TH_ABS_DIF]
            df_aghf_N = df_aghf_N[np.abs(df_aghf_N[f'abs_diff_qd_{ii+1}']) < TH_ABS_DIF]

        # filter by ic_type
        df_croco_N = df_croco_N[df_croco_N['ic_type'] == ic_type]
        if ic_type == "line":
            df_aghf_N = df_aghf_N[df_aghf_N['ic_type'].isnull()]
        else:
            df_aghf_N = df_aghf_N[df_aghf_N['ic_type'] == ic_type]

        best_time_croco = df_croco_N['t_solve'].min()
        max_time_aghf_filter = best_time_croco * PROD_FACTOR_TIME_AGHF
        df_aghf_N_t_solve_filtered = df_aghf_N[df_aghf_N['t_solve'] < max_time_aghf_filter]

        filtered_combo_data_t_solve, filtered_combo_data_u_sq_real, filtered_combo_str_list = \
            get_combo_str_combo_data_aghf(df_aghf_N, TOP_AGHF, COL_SORT)
        data_t_solve_by_croco_t_solve, data_u_sq_by_croco_t_solve, combo_str_by_croco_t_solve = \
            get_combo_str_combo_data_aghf(df_aghf_N_t_solve_filtered, TOP_AGHF, COL_SORT)
        
        # ipdb.set_trace()
        for col_data in COLS_BOXPLOT:
            fig, axs = plt.subplots(1, 3, figsize=(10, 5), sharey=True)
            fig.suptitle(f"N={N}, ic_type={ic_type}, DATA={col_data}")
            croco_combo_data_list, croco_combo_str_list = \
                get_combo_str_combo_data_croco(df_croco_N, col_data)
            axs[0].boxplot(croco_combo_data_list, labels=croco_combo_str_list)
            axs[0].set_title("Crocoddyl")
            plt.setp(axs[0].get_xticklabels(), rotation=45, ha="right", rotation_mode="anchor")

            if col_data == "t_solve":
                axs[1].boxplot(filtered_combo_data_t_solve, labels=filtered_combo_str_list)
                axs[2].boxplot(data_t_solve_by_croco_t_solve, labels=combo_str_by_croco_t_solve)
            elif col_data == "u_sq_real":
                axs[1].boxplot(filtered_combo_data_u_sq_real, labels=filtered_combo_str_list)
                axs[2].boxplot(data_u_sq_by_croco_t_solve, labels=combo_str_by_croco_t_solve)
            else:
                raise ValueError(f"col_data={col_data} not recognized")
            axs[1].set_title("AGHF")
            axs[2].set_title("AGHF filtered by Crocoddyl t_solve")
            plt.setp(axs[1].get_xticklabels(), rotation=45, ha="right", rotation_mode="anchor")
            plt.setp(axs[2].get_xticklabels(), rotation=45, ha="right", rotation_mode="anchor")



        


plt.show()
        
    