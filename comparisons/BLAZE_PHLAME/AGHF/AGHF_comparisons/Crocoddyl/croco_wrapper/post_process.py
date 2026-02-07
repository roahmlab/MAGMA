"""
Functions to:
    - Add success rates
"""

import os
import pandas as pd

def post_process_success(fp_input_csv, ths, fp_output_csv):
    input_df = pd.read_csv(fp_input_csv)
    new_df = input_df.copy()

    for ii, th in enumerate(ths):
        new_df[f"th_{ii+1}"] = th
        new_df[f"success_th_{ii+1}"] = (new_df["inf_norm"] <= th).astype(int)
    
    new_df.to_csv(fp_output_csv)
