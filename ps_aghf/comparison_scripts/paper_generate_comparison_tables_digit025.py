# Generates comparison tables for the paper using th=0.25 for digit with
# obstacles.

import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import ipdb

from common_comparison import gen_unified_comparison_table


name_to_scenarios = {
    'digit_obs': [
        'scenario_2',
        'scenario_4',
        'scenario_6',
        'scenario_8',
    ],
}

FP_FOLDER_AGHF = "/home/cesarch/repos/AGHF/ps_aghf/timing_scripts/storage_single_param"
FP_FOLDER_CROCO = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/timing_scripts/storage_single_param"
FP_FOLDER_ALIG = "/home/cesarch/repos/AGHF/AGHF_comparisons/aligator/timing_scripts/storage_025_digit"

FP_FOLDER_STORE = \
    "/home/cesarch/repos/AGHF/ps_aghf/comparison_scripts/paper_comparison_table_digit_025"

fn_digit_obs = "digit_obs"

method_display_names = {
    "aghf": "PS-AGHF",
    "croco": "Crocoddyl",
    "alig": "Aligator",
}

gen_unified_comparison_table(FP_FOLDER_AGHF, FP_FOLDER_CROCO, 
                             FP_FOLDER_ALIG, FP_FOLDER_STORE, fn_digit_obs,
                             None, None, 
                             method_display_names, [],
                             scenario_names=name_to_scenarios[fn_digit_obs])