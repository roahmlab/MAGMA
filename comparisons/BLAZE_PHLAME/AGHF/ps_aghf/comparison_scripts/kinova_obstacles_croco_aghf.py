"""
    Compare the results between AGHF and croco for the kinova arm constrained by obstacles.
"""

import numpy as np
import pandas as pd
import ipdb
import matplotlib.pyplot as plt
import re

from ps_aghf.comparison import get_best_pset
from ps_aghf.comparison import make_boxplot
from ps_aghf.comparison import filter_df

def extract_k_cons(fp_mat):
    match = re.search(r'k_cons=([\d\.]+)', fp_mat)
    return float(match.group(1)) if match else None

def extract_c_cons(fp_mat):
    match = re.search(r'c_cons=([\d\.]+)', fp_mat)
    return float(match.group(1)) if match else None

pd.set_option('display.max_rows', None)

FP_CSV_AGHF = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs_csv/result_aug_kinova_constrained_worlds_gs_fwd_success_collision_check.csv"
FP_CSV_CROCO = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/kinova_constrained_obstacles_from_scenarios/data_table_croco_obs_collision_check.csv"

TIMEOUT_T_SOLVE = 60 * 5
TOP_K = 2
SUCCESS_COL = "success_th_1"

# this only affects the scatter
N_SUCCESS_LB = 13 # lower bound

df_aghf = pd.read_csv(FP_CSV_AGHF)
df_croco = pd.read_csv(FP_CSV_CROCO)

# Remove scenario 101
df_aghf = df_aghf[df_aghf['scenario_idx'] != 101].reset_index(drop=True)
df_croco = df_croco[df_croco['scenario_idx'] != 101].reset_index(drop=True)

# create k_cons column for AGHF
df_aghf['k_cons'] = df_aghf['fp'].apply(extract_k_cons)
df_aghf['c_cons'] = df_aghf['fp'].apply(extract_c_cons)

# filter by avoiding obstacles
df_croco = df_croco[df_croco['obs_check'] == '1']
df_aghf = df_aghf[df_aghf['obs_check'] == '1']

# ipdb.set_trace()


# add columns corresponding to inf norm for position and velocity separately
cols_pos = [f"abs_diff_q_{ii+1}" for ii in range(7)]
cols_vel = [f"abs_diff_qd_{ii+1}" for ii in range(7)]

df_aghf["pos_inf_norm"] = df_aghf[cols_pos].max(axis=1)
df_aghf["vel_inf_norm"] = df_aghf[cols_vel].max(axis=1)

df_croco["pos_inf_norm"] = df_croco[cols_pos].max(axis=1)
df_croco["vel_inf_norm"] = df_croco[cols_pos].max(axis=1)

pset_aghf = ["p", "k", "k_controller", "k_cons", "c_cons"]
pset_croco = ['k_controller', 'weight_x', 'weight_u', 'weight_xf', 'dt', 'weight_obs', 'weight_obs_fin', 'alpha_log']

# NOTE: FILTER CROCO BY dt
# df_croco = df_croco[df_croco["dt"] == 1e-3]

# filter out the rows that timed out
df_aghf = df_aghf[df_aghf["t_solve"] <= TIMEOUT_T_SOLVE].reset_index(drop=True)
df_croco = df_croco[df_croco["t_solve"] <= TIMEOUT_T_SOLVE].reset_index(drop=True)

#th1 0.05, th2 0.1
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
    "inf_norm": "mean",
    "pos_inf_norm": "mean",
    "vel_inf_norm": "mean",
}).reset_index()

gr_croco = curr_croco.groupby(pset_croco).agg({
    "success_th_1": "sum",
    "success_th_2": "sum",
    "u_sq_soln": "mean",
    "u_sq_real": "mean",
    "t_solve": "mean",
    "inf_norm": "mean",
    "pos_inf_norm": "mean",
    "vel_inf_norm": "mean",    
}).reset_index()

# make scatter plots

# filter by successes
gr_aghf_all = gr_aghf[gr_aghf["success_th_1"] >= N_SUCCESS_LB]
gr_croco_all = gr_croco[gr_croco["success_th_1"] >= N_SUCCESS_LB]

fig, ax = plt.subplots()

# Scatter plot for gr_aghf with color map based on 'success_th_1'
# ipdb.set_trace()
sc1 = ax.scatter(gr_aghf_all["best_u_sq_real"], gr_aghf_all["t_solve"], c=gr_aghf_all[SUCCESS_COL], cmap='copper', label='AGHF')

# Scatter plot for gr_croco with color map based on 'success_th_1'
sc2 = ax.scatter(gr_croco_all["u_sq_real"], gr_croco_all["t_solve"], c=gr_croco_all[SUCCESS_COL], cmap='winter', label='CROCO')

# ipdb.set_trace()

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

# Make boxplots
best_u_aghf = get_best_pset(gr_aghf, [SUCCESS_COL, "best_u_sq_real"], ascending=[False, True], top_k=TOP_K, pset_keys=pset_aghf)
best_t_aghf = get_best_pset(gr_aghf, [SUCCESS_COL, "t_solve"], ascending=[False, True], top_k=TOP_K, pset_keys=pset_aghf)

best_u_croco = get_best_pset(gr_croco, [SUCCESS_COL, "u_sq_real"], ascending=[False, True], top_k=TOP_K, pset_keys=pset_croco)
best_t_croco = get_best_pset(gr_croco, [SUCCESS_COL, "t_solve"], ascending=[False, True], top_k=TOP_K, pset_keys=pset_croco)

# get y lim for u^2 real
max_u_aghf = filter_df(gr_aghf, best_u_aghf + best_t_aghf)["best_u_sq_real"].max()
max_t_aghf = filter_df(gr_aghf, best_t_aghf + best_u_aghf)["t_solve"].max()
max_u_croco = filter_df(gr_croco, best_u_croco + best_t_croco)["u_sq_real"].max()
max_t_croco = filter_df(gr_croco, best_u_croco + best_t_croco)["t_solve"].max()
# ipdb.set_trace()
u_max = max([max_u_aghf, max_u_croco])
t_max = max([max_t_aghf, max_t_croco])

# make_boxplot(curr_aghf, best_u_aghf + best_t_aghf, cols_plot_aghf, pset_aghf, f"AGHF n_links={7}", u_max, t_max)
# make_boxplot(curr_croco, best_u_croco + best_t_croco, cols_plot_croco, pset_croco, f"Croco n_links={7}", u_max, t_max)

# ipdb.set_trace()

# Show the plot
plt.show()