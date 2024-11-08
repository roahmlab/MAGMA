# Loads the sequential results produced by aghf, croco
# Create a single barplot that compares croco and aghf for 1-5link pendulum
# kinova scenario 22 no obstacles, digit step no obstacles

import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import ipdb

from common_comparison import get_all_scenario_names
from common_comparison import group_results
from common_comparison import gen_comparison_by_scenario_name
    


list_fn_params = [
    "pendulum_params_small_gains.pkl",

    # "scenario_name=scenario_12_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_22_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_48_no_obs_kinova_no_obs_small_gains.pkl",
    # "scenario_name=scenario_65_no_obs_kinova_no_obs_small_gains.pkl",
    
    "digit_step_no_obstacles_large_gains.pkl",
]

FP_FOLDER_AGHF = "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage"
FP_FOLDER_CROCO = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/timing_scripts/storage"
FP_FOLDER_ALIG = "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage"

FP_FOLDER_PARAMS = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/best_parameters/"
FP_FOLDER_STORE = "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/scalability_plots"

# hardcoded for scenario 22
# scenario_order = [
#     ("scenario_pendulum_swingup_n_links=1", "1 Link Pendulum(1 DOF)"),
#     ("scenario_pendulum_swingup_n_links=2", "2 Link Pendulum(2 DOF)"),
#     ("scenario_pendulum_swingup_n_links=3", "3 Link Pendulum(3 DOF)"),
#     ("scenario_pendulum_swingup_n_links=4", "4 Link Pendulum(4 DOF)"),
#     ("scenario_pendulum_swingup_n_links=5", "5 Link Pendulum(5 DOF)"),
#     ("scenario_22_no_obs", "Kinova(7 DOF)"),
#     ("scenario_step", "Pinned Digit(22 DOF)"),
# ]

scenario_order = [
    ("scenario_pendulum_swingup_n_links=1", "1"),
    ("scenario_pendulum_swingup_n_links=2", "2"),
    ("scenario_pendulum_swingup_n_links=3", "3"),
    ("scenario_pendulum_swingup_n_links=4", "4"),
    ("scenario_pendulum_swingup_n_links=5", "5"),
    ("scenario_22_no_obs", "7"),
    ("scenario_step", "22"),
]


method_colors = {
    "croco": "#FFA719",
    "aghf": "#1C7709",
    "or_aghf": "#00FFFF",
}

method_display_names = {
    "aghf": "Phlame",
    "croco": "Crocoddyl",
    "or_aghf": "Original AGHF",
}

folders_aghf = [ f for f in os.listdir(FP_FOLDER_AGHF) \
    if f.endswith("csv") ]
folders_croco = os.listdir(FP_FOLDER_CROCO)
folders_alig = os.listdir(FP_FOLDER_ALIG)

all_scenario_names = get_all_scenario_names(FP_FOLDER_PARAMS, list_fn_params)
# ipdb.set_trace()
all_dict_data = []
for scenario_name in all_scenario_names:
    # if scenario_name == "scenario_22_no_obs":
    #     ipdb.set_trace()
    res_aghf = group_results(scenario_name, FP_FOLDER_AGHF, folders_aghf)
    res_croco = group_results(scenario_name, FP_FOLDER_CROCO, folders_croco)
    all_dict_data.append(res_aghf)
    all_dict_data.append(res_croco)

fp_u2 = os.path.join(FP_FOLDER_STORE, "scalability_u2.pdf")
fp_t_solve = os.path.join(FP_FOLDER_STORE, "scalability_t_solve.pdf")
# gen_scalability_plot(all_dict_data, fp_u2, "avg_u2", scenario_order, method_colors, method_display_names, y_log=True)
# gen_scalability_plot(all_dict_data, fp_t_solve, "avg_t_solve", scenario_order, method_colors, method_display_names, y_log=True)
    
# ipdb.set_trace()

# gen_comparison_by_scenario_name(all_dict_data, fp_u2, "avg_u2", 
#                                 scenario_order, method_colors, 
#                                 method_display_names, y_log=True)

# Add original AGHF implementation data manually
data_or_aghf = [
    {
     'avg_t_solve': 0.0865, 
     'std_t_solve': 0, 
     'scenario_name': 'scenario_pendulum_swingup_n_links=1', 
     'method_name': 'or_aghf',
     },
    {
     'avg_t_solve': 0.189, 
     'std_t_solve': 0, 
     'scenario_name': 'scenario_pendulum_swingup_n_links=2', 
     'method_name': 'or_aghf',
     },
    {
     'avg_t_solve': 1.272, 
     'std_t_solve': 0, 
     'scenario_name': 'scenario_pendulum_swingup_n_links=3', 
     'method_name': 'or_aghf',
     },
    {
     'avg_t_solve': 13382.14, 
     'std_t_solve': 0, 
     'scenario_name': 'scenario_pendulum_swingup_n_links=4', 
     'method_name': 'or_aghf',
     },
]

ipdb.set_trace()
gen_comparison_by_scenario_name(all_dict_data + data_or_aghf, fp_t_solve, "avg_t_solve",
                                scenario_order, method_colors, 
                                method_display_names, y_log=True)
