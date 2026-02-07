"""
Compare the results between AGHF and croco for 1-5 links unconstrained on the lower half plane.
"""
import numpy as np
import pandas as pd
import ipdb
import matplotlib.pyplot as plt

from ps_aghf.comparison import get_best_pset
from ps_aghf.comparison import make_boxplot
from ps_aghf.comparison import filter_df

pd.set_option('display.max_rows', None)


FP_CSV_AGHF = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_1p_5p_lower_half_gs_csv/result_aug_1p_5p_lower_half_gs_fwd_success.csv"
FP_CSV_CROCO = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage_csv/data_1_5_link_uncontrained_lower_half_plane_croco_gs_x_xf_u_SUCCESS.csv"

TIMEOUT_T_SOLVE = 60 * 5
TOP_K = 2
N_SUCCESSES = 0

df_aghf = pd.read_csv(FP_CSV_AGHF)
df_croco = pd.read_csv(FP_CSV_CROCO)

pset_aghf = ["p", "k", "k_controller"]
pset_croco = ['k_controller', 'weight_x', 'weight_u', 'weight_xf', 'dt']

N_list = [5]
# N_list = [1]

# filter out the rows that timed out
df_aghf = df_aghf[df_aghf["t_solve"] <= TIMEOUT_T_SOLVE].reset_index(drop=True)
df_croco = df_croco[df_croco["t_solve"] <= TIMEOUT_T_SOLVE].reset_index(drop=True)

# Filter by k_controller
# df_aghf = df_aghf[df_aghf.k_controller == 0.0]
# df_croco = df_croco[df_croco.k_controller == 0.0]


#th1 0.05, th2 0.1
success_col = "success_th_1"
cols_plot_aghf = ["best_u_sq_real", "t_solve", "success_th_1", "success_th_2"]
cols_plot_croco = ["u_sq_real", "t_solve", "success_th_1", "success_th_2"]

for ii in N_list:
    
    curr_aghf = df_aghf[(df_aghf.N == ii) ].reset_index(drop=True)
    curr_croco = df_croco[(df_croco.N == ii) ].reset_index(drop=True)

    # gr_aghf = curr_aghf.groupby(pset_aghf).agg({
    #     "success_th_1": "sum",
    #     "success_th_2": "sum",
    #     "best_u_sq_aghf": "mean",
    #     "best_u_sq_real": "mean",
    #     "t_solve": "mean",
    # }).sort_values(["success_th_1", "best_u_sq_real"], ascending=[False, True])
    # gr_aghf = gr_aghf[gr_aghf.success_th_1==15]

    # gr_croco = curr_croco.groupby(pset_croco).agg({
    #     "success_th_1": "sum",
    #     "success_th_2": "sum",
    #     "u_sq_soln": "mean",
    #     "u_sq_real": "mean",
    #     "t_solve": "mean",
    # }).sort_values(["success_th_1", "u_sq_real"], ascending=[False, True])
    # gr_croco = gr_croco[gr_croco.success_th_1 == 15]

    # gr_aghf = gr_aghf[gr_aghf[success_col]==15]
    # gr_aghf_u_sq_real = gr_aghf.sort_values(["best_u_sq_real"], ascending=True)
    # gr_aghf_t_solve = gr_aghf.sort_values(["t_solve"], ascending=True)

    # gr_croco = gr_croco[gr_croco[success_col] == 15]
    # gr_croco_u_sq_real = gr_croco.sort_values("u_sq_real", ascending=True)
    # gr_croco_t_solve = gr_croco.sort_values("t_solve", ascending=True)

    gr_aghf = curr_aghf.groupby(pset_aghf).agg({
        "success_th_1": "sum",
        "success_th_2": "sum",
        "best_u_sq_aghf": "mean",
        "best_u_sq_real": "mean",
        "t_solve": "mean",
    }).reset_index()
    
    gr_croco = curr_croco.groupby(pset_croco).agg({
        "success_th_1": "sum",
        "success_th_2": "sum",
        "u_sq_soln": "mean",
        "u_sq_real": "mean",
        "t_solve": "mean",
    }).reset_index()

    
    # make scatter plot
    # gr_aghf.plot.scatter(x="best_u_sq_real", y="t_solve", c="success_th_1")
    # gr_croco.plot.scatter(x="u_sq_real", y="t_solve", c="success_th_1")


    # ipdb.set_trace()

    gr_aghf_all = gr_aghf[gr_aghf["success_th_1"] >= N_SUCCESSES]
    gr_croco_all = gr_croco[gr_croco["success_th_1"] >= N_SUCCESSES]
    fig, ax = plt.subplots()
    ax.set_title(f"Pendulum {ii} links.")

    # Scatter plot for gr_aghf with color map based on 'success_th_1'
    sc1 = ax.scatter(gr_aghf_all["best_u_sq_real"], gr_aghf_all["t_solve"], c=gr_aghf_all["success_th_1"], cmap='copper', label='AGHF')

    # Scatter plot for gr_croco with color map based on 'success_th_1'
    sc2 = ax.scatter(gr_croco_all["u_sq_real"], gr_croco_all["t_solve"], c=gr_croco_all["success_th_1"], cmap='winter', label='CROCO')

    # Add a legend
    ax.legend()

    # Add colorbars for both scatter plots
    cbar1 = plt.colorbar(sc1, ax=ax)
    cbar1.set_label('Success TH 1 - AGHF')
    cbar2 = plt.colorbar(sc2, ax=ax)
    cbar2.set_label('Success TH 1 - CROCO')

    # Set labels for the axes
    ax.set_xlabel("u^2 real")
    ax.set_ylabel("t_solve")

    # Show the plot
    # plt.show()

    # ipdb.set_trace()

    best_u_aghf = get_best_pset(gr_aghf, [success_col, "best_u_sq_real"], ascending=[False, True], top_k=TOP_K, pset_keys=pset_aghf)
    best_t_aghf = get_best_pset(gr_aghf, [success_col, "t_solve"], ascending=[False, True], top_k=TOP_K, pset_keys=pset_aghf)

    best_u_croco = get_best_pset(gr_croco, [success_col, "u_sq_real"], ascending=[False, True], top_k=2, pset_keys=pset_croco)
    best_t_croco = get_best_pset(gr_croco, [success_col, "t_solve"], ascending=[False, True], top_k=2, pset_keys=pset_croco)

    # get y lim for u^2 real
    max_u_aghf = filter_df(gr_aghf, best_u_aghf + best_t_aghf)["best_u_sq_real"].max()
    max_t_aghf = filter_df(gr_aghf, best_t_aghf + best_u_aghf)["t_solve"].max()
    max_u_croco = filter_df(gr_croco, best_u_croco + best_t_croco)["u_sq_real"].max()
    max_t_croco = filter_df(gr_croco, best_u_croco + best_t_croco)["t_solve"].max()
    # ipdb.set_trace()
    u_max = max([max_u_aghf, max_u_croco])
    t_max = max([max_t_aghf, max_t_croco])

    make_boxplot(curr_aghf, best_u_aghf + best_t_aghf, cols_plot_aghf, pset_aghf, f"AGHF n_links={ii}", u_max, t_max)
    make_boxplot(curr_croco, best_u_croco + best_t_croco, cols_plot_croco, pset_croco, f"Croco n_links={ii}", u_max, t_max)

    # analysis on the intersection, using as reference the scenarios that correspond to the best croco
    # get scenarios that correspond to best_u_croco[0]
    res_df = filter_df(curr_croco, [best_u_croco[0]])
    scenario_indices = list(res_df[res_df[success_col]==1]["cases_idx"])
    gr_aghf_int = curr_aghf[curr_aghf["scenario_idx"].isin(scenario_indices)].groupby(pset_aghf).agg({
        "success_th_1": "sum",
        "success_th_2": "sum",
        "best_u_sq_aghf": "mean",
        "best_u_sq_real": "mean",
        "t_solve": "mean",
    }).reset_index()
    
    gr_croco_int = curr_croco[curr_croco["cases_idx"].isin(scenario_indices)].groupby(pset_croco).agg({
        "success_th_1": "sum",
        "success_th_2": "sum",
        "u_sq_soln": "mean",
        "u_sq_real": "mean",
        "t_solve": "mean",
    }).reset_index()

    max_croco_success = gr_croco_int[success_col].max()
    gr_aghf_int = gr_aghf_int[gr_aghf_int[success_col] == max_croco_success]
    gr_croco_int = gr_croco_int[gr_croco_int[success_col] == max_croco_success]

    ipdb.set_trace()


    fig, ax = plt.subplots()
    ax.set_title(f"intersection: Pendulum {ii} links.")

    # Scatter plot for gr_aghf with color map based on 'success_th_1'
    sc1 = ax.scatter(gr_aghf_int["best_u_sq_real"], gr_aghf_int["t_solve"], c=gr_aghf_int["success_th_1"], cmap='copper', label='AGHF')

    # Scatter plot for gr_croco with color map based on 'success_th_1'
    sc2 = ax.scatter(gr_croco_int["u_sq_real"], gr_croco_int["t_solve"], c=gr_croco_int["success_th_1"], cmap='winter', label='CROCO')

    # Add a legend
    ax.legend()

    # Add colorbars for both scatter plots
    cbar1 = plt.colorbar(sc1, ax=ax)
    cbar1.set_label('Success TH 1 - AGHF')
    cbar2 = plt.colorbar(sc2, ax=ax)
    cbar2.set_label('Success TH 1 - CROCO')

    # Set labels for the axes
    ax.set_xlabel("u^2 real")
    ax.set_ylabel("t_solve")



    # ipdb.set_trace()

    # print("ii: ", ii)
    # print("AGHF: ")
    # print(gr_aghf_u_sq_real.head(2))
    # print(gr_aghf_t_solve.head(2))
    # # print(gr_aghf)
    # print("-"*55)
    # print("Croco: ")
    # print(gr_croco_u_sq_real.head(2))
    # print(gr_croco_t_solve.head(2))
    # # print(gr_croco)
    # print("-"*55)
    # ipdb.set_trace()

# gr_aghf.sort_values(by='success_th_1', ascending=False)
# gr_croco.sort_values(by='success_th_1', ascending=False)
plt.show()
ipdb.set_trace()