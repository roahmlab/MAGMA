"""
Process grid search results for kinova on challenging sparrows scenarios
and try to find a single set of parameters that works for most of them
"""

import hashlib
import os
# from .utils import get_semi_unique_identifier
import pandas as pd
import ipdb

def get_unique_identifier(instance):
    """
    Generate a unique identifier based on specific attributes of a ParameterSetActivated instance.

    Args:
        - instance: An instance of ParameterSetActivated

    Returns:
        - str: A unique identifier
    """

    # Extract relevant attributes
    params = [
        instance.s_max, 
        instance.k, 
        instance.abs_tol, 
        instance.rel_tol, 
        instance.p, instance.N, 
        instance.c_cons_obs, instance.k_cons_obs, 
        instance.c_cons_state, instance.k_cons_state, 
        instance.c_cons_input, instance.k_cons_input, 
        instance.k_cons_box, instance.c_cons_box
    ]

    # Convert everything to a string representation
    params_str = str(params)

    # Generate a hash value
    unique_id = hashlib.md5(params_str.encode()).hexdigest()

    return unique_id

def load_pickle(fp):
    """Load a pickle file using pandas."""
    return pd.read_pickle(fp)


FP_CSV_FOLDER = '/mnt/ws-frb/projects/PHLAME/RSS_gs_1_29_boxes_kinova_csv'
FP_PKLS_FOLDER = '/mnt/ws-frb/projects/PHLAME/RSS_gs_1_29_boxes_kinova'

FN_CSV = 'result_RSS_gs_1_29_boxes_kinova_fwd_success.csv'

FP_CSV = os.path.join(FP_CSV_FOLDER, FN_CSV)

df = pd.read_csv(FP_CSV)

# column fp represents the location of a pickle
"""
For each row read the pickle corresponding to fp. The loaded will be a Result.
Then you can do result.pset_ph1 to obtain the parameter set of phase1
You can do result.pset_ph2 to obtain the parameter set of phase 2
Then, obtain the unique identified of pset_ph1 and pset_ph2 using get_Unique_identifier.
Make a unique identifier that combines both, it can be just a concatenation if that works
Add a new column with the unique identifier called "uid"
"""

# Iterate over each row in the DataFrame
uids = []
uids_ph1 = []
uids_ph2 = []
for idx, row in df.iterrows():
    pickle_fp = row['fp']  # Filepath to the pickle file
    
    try:
        result = load_pickle(pickle_fp)  # Load the pickle
        
        # Get parameter sets for phase 1 and phase 2
        pset_ph1 = result.pset_ph1
        pset_ph2 = result.pset
        
        # Generate unique identifiers for both parameter sets
        uid_ph1 = get_unique_identifier(pset_ph1)
        uid_ph2 = get_unique_identifier(pset_ph2)
        
        # Combine both unique identifiers
        combined_uid = f"{uid_ph1}_{uid_ph2}"
        uids.append(combined_uid)
        uids_ph1.append(uid_ph1)
        uids_ph2.append(uid_ph2)
    except Exception as e:
        print(f"Error processing {pickle_fp}: {e}")
        uids.append(None)

# Add the new column to the DataFrame
df['uid'] = uids
df['uid_ph1'] = uids_ph1
df['uid_ph2'] = uids_ph2

all_data_succ = df.groupby(['uid', 'scenario_name'])\
    .agg({'average_box_obs_vio': 'mean'})\
        .reset_index().sort_values(by='average_box_obs_vio', ascending=True)

df_succ = all_data_succ[all_data_succ['average_box_obs_vio'] == 0.0]\
    .groupby('uid').count().reset_index()\
        .sort_values('scenario_name', ascending=False)
        
max_succ = df_succ['scenario_name'].max()

uid_successes = df_succ[df_succ['scenario_name'] == max_succ]['uid'].tolist()

df_best = df[df['uid'].isin(uid_successes)]

df_best.groupby(['uid', 'scenario_name'])

selected_ones = df_best.groupby(['uid', 'scenario_name', 'fp']).agg({'average_box_obs_vio': 'mean'}).reset_index()

best_in_success = selected_ones[selected_ones['average_box_obs_vio'] == 0]

uid_best_in_success = best_in_success['uid'].tolist()

extra_data = df[df['uid'].isin(uid_best_in_success)].groupby('uid').agg({'average_box_obs_vio': 'mean'})

extra_data = extra_data.rename(columns={'average_box_obs_vio': 'mean_average_box_obs_vio'}).reset_index()

df_fin = pd.merge(best_in_success, extra_data, how='left', on='uid')

df_fin = df_fin.sort_values('mean_average_box_obs_vio', ascending=True)



ipdb.set_trace()