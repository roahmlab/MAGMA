import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import ipdb


# from .common_comparison import get_all_scenario_names
# from .common_comparison import group_results
# from .common_comparison import gen_comparison_by_scenario_name
from .common_comparison import gen_comparison_by_scenario_name_all
    

list_fn_params = [
    "scenario_name=scenario_12_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_22_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_48_no_obs_kinova_no_obs_small_gains.pkl",
    "scenario_name=scenario_65_no_obs_kinova_no_obs_small_gains.pkl",
]

list_fn_params_obs = [
    "scenario_name=scenario_12_kinova_obs_small_gains.pkl",
    "scenario_name=scenario_22_kinova_obs_small_gains.pkl",
    "scenario_name=scenario_48_kinova_obs_small_gains.pkl",
    "scenario_name=scenario_65_kinova_obs_small_gains.pkl",    
]

list_fn_params_obs_digit = [
    "scenario_name=scenario_2-digit_obstacles_large_gains.pkl",
    "scenario_name=scenario_4-digit_obstacles_large_gains.pkl",
    "scenario_name=scenario_6-digit_obstacles_large_gains.pkl",
    "scenario_name=scenario_8-digit_obstacles_large_gains.pkl",
]

scenario_order = [
    ("scenario_12_no_obs", "Scenario 1"),
    ("scenario_22_no_obs", "Scenario 2"),
    ("scenario_48_no_obs", "Scenario 3"),
    ("scenario_65_no_obs", "Scenario 4"),
]

scenario_order_obs = [
    ("scenario_12", "Scenario 1 with obstacles"),
    ("scenario_22", "Scenario 2 with obstacles"),
    ("scenario_48", "Scenario 3 with obstacles"),
    ("scenario_65", "Scenario 4 with obstacles"),    
]

scenario_order_obs_digit = [
    ("scenario_2", "Scenario 1: radius=1cm"),
    ("scenario_4", "Scenario 2: radius=7.4cm"),
    ("scenario_6", "Scenario 3: radius=13.9cm"),
    ("scenario_8", "Scenario 4: radius=20.3cm"),     
]

method_colors = {
    "croco": "#FFA719",
    "aghf": "#1C7709",
    "alig": "#D3168A",
}

method_display_names = {
    "aghf": "PS-AGHF",
    "croco": "Crocoddyl",
    "alig": "Aligator",
}


FP_FOLDER_AGHF = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage"
FP_FOLDER_CROCO = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/timing_scripts/storage"
FP_FOLDER_STORE = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/comparison_barplot_figures"
FP_FOLDER_PARAMS = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"
FP_FOLDER_ALIG = "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage"

fn_kino_no_obs = "kinova_no_obstacles"
fn_kino_obs = "kinova_obstacles"
fn_digit_obs = "digit_obstacles"

gen_comparison_by_scenario_name_all(fp_folder_aghf=FP_FOLDER_AGHF, 
                                    fp_folder_croco=FP_FOLDER_CROCO,
                                    fp_folder_alig=None,
                                    fp_folder_store=FP_FOLDER_STORE, 
                                    fn_store=fn_kino_no_obs,
                                    fp_folder_params=FP_FOLDER_PARAMS,
                                    list_fn_params=list_fn_params,
                                    scenario_order=scenario_order,
                                    method_colors=method_colors,
                                    method_display_names=method_display_names,
                                    y_log_u2=False,
                                    y_log_t_solve=True,
                                    )

gen_comparison_by_scenario_name_all(fp_folder_aghf=FP_FOLDER_AGHF, 
                                    fp_folder_croco=FP_FOLDER_CROCO,
                                    fp_folder_alig=FP_FOLDER_ALIG,
                                    fp_folder_store=FP_FOLDER_STORE, 
                                    fn_store=fn_kino_obs,
                                    fp_folder_params=FP_FOLDER_PARAMS,
                                    list_fn_params=list_fn_params_obs,
                                    scenario_order=scenario_order_obs,
                                    method_colors=method_colors,
                                    method_display_names=method_display_names,
                                    y_log_u2=False,
                                    y_log_t_solve=True,
                                    )

gen_comparison_by_scenario_name_all(fp_folder_aghf=FP_FOLDER_AGHF, 
                                    fp_folder_croco=FP_FOLDER_CROCO,
                                    fp_folder_alig=FP_FOLDER_ALIG,
                                    fp_folder_store=FP_FOLDER_STORE, 
                                    fn_store=fn_digit_obs,
                                    fp_folder_params=FP_FOLDER_PARAMS,
                                    list_fn_params=list_fn_params_obs_digit,
                                    scenario_order=scenario_order_obs_digit,
                                    method_colors=method_colors,
                                    method_display_names=method_display_names,
                                    y_log_u2=False,
                                    y_log_t_solve=True,
                                    force_methods=['alig'],
                                    )