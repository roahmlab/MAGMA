import os
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.utils import load_from_pickle
from ps_aghf.post_processing import PostProcessing
from ps_aghf.parameter_set import generate_parameter_sets
import pandas as pd


# Function to extract values from 'name' column
def extract_values(row):
    parts = row['name'].split('-')
    ic_type = parts[parts.index('ic') + 1]
    trial_idx = parts[parts.index('trial') + 1]
    return pd.Series([ic_type, trial_idx])

FP_FOLDER_CSV = os.path.join(os.getcwd(), "storage/", "data_1_LINK_multiple_scenarios_csv")
FN_TABLE_INPUT = "result_1_LINK_multiple_scenarios.csv"
FN_TABLE_OUTPUT = "result_1_LINK_multiple_scenarios_corrected.csv"
FP_TABLE_INPUT = os.path.join(FP_FOLDER_CSV, FN_TABLE_INPUT)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_CSV, FN_TABLE_OUTPUT)

df_input = pd.read_csv(FP_TABLE_INPUT)

df_corrected = df_input.copy()

# Apply the function to each row and assign the results to new columns
df_corrected[['ic_type', 'trial_idx']] = df_corrected.apply(extract_values, axis=1)

# save dataframe to csv
df_corrected.to_csv(FP_TABLE_OUTPUT, index=False)