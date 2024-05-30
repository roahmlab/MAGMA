"""
    Compare the results between AGHF and croco for the kinova arm unconstrained on 12 pre-selected TRAILS.
"""

import numpy as np
import pandas as pd
import ipdb
import matplotlib.pyplot as plt

from ps_aghf.comparison import get_best_pset
from ps_aghf.comparison import make_boxplot
from ps_aghf.comparison import filter_df

pd.set_option('display.max_rows', None)

FP_CSV_AGHF = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_unconstrained_worlds_gs_csv/result_aug_kinova_unconstrained_worlds_gs_fwd_success.csv"
FP_CSV_CROCO = "data_kinova_12_trails_croco_gs_x_xf_u.csv"

TIMEOUT_T_SOLVE = 60 * 5
TOP_K = 2

N_SUCCESS_LB = 12 # lower bound

df_aghf = pd.read_csv(FP_CSV_AGHF)
df_croco = pd.read_csv(FP_CSV_CROCO)

pset_aghf = ["p", "k", "k_controller"]
pset_croco = ['k_controller', 'weight_x', 'weight_u', 'weight_xf', 'dt']

# filter out the rows that timed out
df_aghf = df_aghf[df_aghf["t_solve"] <= TIMEOUT_T_SOLVE].reset_index(drop=True)
df_croco = df_croco[df_croco["t_solve"] <= TIMEOUT_T_SOLVE].reset_index(drop=True)

#th1 0.05, th2 0.1
success_col = "success_th_1"
cols_plot_aghf = ["best_u_sq_real", "t_solve", "success_th_1", "success_th_2"]
cols_plot_croco = ["u_sq_real", "t_solve", "success_th_1", "success_th_2"]

curr_aghf = df_aghf.copy()
curr_croco = df_croco.copy()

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

# make scatter plots

# filter by successes
gr_aghf_all = gr_aghf[gr_aghf["success_th_1"] >= N_SUCCESS_LB]
gr_croco_all = gr_croco[gr_croco["success_th_1"] >= N_SUCCESS_LB]

fig, ax = plt.subplots()

# Scatter plot for gr_aghf with color map based on 'success_th_1'
sc1 = ax.scatter(gr_aghf_all["best_u_sq_real"], gr_aghf_all["t_solve"], c=gr_aghf_all["success_th_1"], cmap='viridis', label='AGHF')

# Scatter plot for gr_croco with color map based on 'success_th_1'
sc2 = ax.scatter(gr_croco_all["u_sq_real"], gr_croco_all["t_solve"], c=gr_croco_all["success_th_1"], cmap='plasma', label='CROCO')

# Add a legend
ax.legend()

# Add colorbars for both scatter plots
cbar1 = plt.colorbar(sc1, ax=ax)
cbar1.set_label('Success TH 1 - AGHF')
cbar2 = plt.colorbar(sc2, ax=ax)
cbar2.set_label('Success TH 1 - CROCO')

# Set labels for the axes
ax.set_xlabel("u_sq_real / best_u_sq_real")
ax.set_ylabel("t_solve")

# Make boxplots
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

make_boxplot(curr_aghf, best_u_aghf + best_t_aghf, cols_plot_aghf, pset_aghf, f"AGHF n_links={7}", u_max, t_max)
make_boxplot(curr_croco, best_u_croco + best_t_croco, cols_plot_croco, pset_croco, f"Croco n_links={7}", u_max, t_max)

# Show the plot
plt.show()