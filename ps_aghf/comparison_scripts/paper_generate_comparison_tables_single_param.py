import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import ipdb

from common_comparison import gen_unified_comparison_table

name_to_scenarios = {
    'kinova_no_obs': [
        'scenario_12_no_obs', 
        'scenario_22_no_obs', 
        'scenario_48_no_obs',
        'scenario_65_no_obs', 
        'scenario_13_no_obs',
        'scenario_19_no_obs', 
        'scenario_29_no_obs', 
        'scenario_56_no_obs',
        'scenario_75_no_obs', 
        'scenario_26_no_obs',
    ],
    'digit_no_obs': [
        'scenario_step',
        'scenario_stretch',
    ],
    'digit_obs': [
        'scenario_2',
        'scenario_4',
        'scenario_6',
        'scenario_8',
    ],
    'kinova_obs': [
        'test_easy_1', 
        'test_easy_2', 
        'test_easy_3',
        'test_easy_4',
        'test_easy_5',
        'test_easy_6', 
        'test_easy_7', 
        'test_easy_8',
        'test_easy_9', 
        'test_easy_10',
        # 'test_hard_1', 
        # 'test_hard_2', 
        # 'test_hard_3',
        # 'test_hard_4', 
        # 'test_hard_5',
        # 'test_hard_6', 
        # 'test_hard_7', 
        # 'test_hard_8',
        # 'test_hard_9', 
        # 'test_hard_10'
    ]
}

FP_FOLDER_AGHF = "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param"
FP_FOLDER_CROCO = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/timing_scripts/storage_single_param"
FP_FOLDER_ALIG = "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_single_param"

FP_FOLDER_STORE = \
    "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/paper_comparison_tables_single_param"
# FP_FOLDER_PARAMS = "/home/cesarch/repos/AGHF/new_pseudo_spectral/psaghf/comparison_scripts/best_parameters/"

fn_kino_no_obs = "kinova_no_obs"
fn_digit_no_obs = "digit_no_obs"
fn_digit_obs = "digit_obs"
fn_kinova_obs = "kinova_obs"
method_display_names = {
    "aghf": "PS-AGHF",
    "croco": "Crocoddyl",
    "alig": "Aligator",
}

# gen_unified_comparison_table(FP_FOLDER_AGHF, FP_FOLDER_CROCO, 
#                                  FP_FOLDER_ALIG, FP_FOLDER_STORE, fn_kino_no_obs,
#                                  None, None, 
#                                  method_display_names, [],
#                                  scenario_names=name_to_scenarios[fn_kino_no_obs])

# gen_unified_comparison_table(FP_FOLDER_AGHF, FP_FOLDER_CROCO, 
#                                  FP_FOLDER_ALIG, FP_FOLDER_STORE, fn_digit_no_obs,
#                                  None, None, 
#                                  method_display_names, [],
#                                  scenario_names=name_to_scenarios[fn_digit_no_obs])

# gen_unified_comparison_table(FP_FOLDER_AGHF, FP_FOLDER_CROCO, 
#                              FP_FOLDER_ALIG, FP_FOLDER_STORE, fn_digit_obs,
#                              None, None, 
#                              method_display_names, ['alig'],
#                              scenario_names=name_to_scenarios[fn_digit_obs])

gen_unified_comparison_table(FP_FOLDER_AGHF, FP_FOLDER_CROCO, 
                             FP_FOLDER_ALIG, FP_FOLDER_STORE, fn_kinova_obs,
                             None, None, 
                             method_display_names, [],
                             scenario_names=name_to_scenarios[fn_kinova_obs])