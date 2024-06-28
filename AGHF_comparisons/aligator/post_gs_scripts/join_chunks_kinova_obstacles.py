import pandas as pd
import os

# FOLDER_NAME = "chunks_kinova_constrained_obstacles_from_scenarios_aligator"

FOLDER_NAME = "chunks_kinova_constrained_obstacles_from_scenarios_aligator_timeout_20min"

fp_chunks_folder = os.path.abspath( os.path.join(os.getcwd(), "storage", FOLDER_NAME))

chunk_folders = list( filter(lambda x: x.startswith("chunk"), os.listdir(fp_chunks_folder)) )
fn_table = "data_table_croco_obs.csv"
fn_output = "aligator_kinova_obs_all.csv"

all_dfs = []
for ii, chunk_folder in enumerate(chunk_folders):
    print(f"Progress: {ii} / {len(chunk_folders)}")
    fp_chunk_folder = os.path.join(fp_chunks_folder, chunk_folder)
    fp_csv = os.path.join(fp_chunk_folder, fn_table)
    all_dfs.append( pd.read_csv(fp_csv) )

df = pd.concat(all_dfs, sort=False)
fp_res = os.path.join(fp_chunks_folder, fn_output)
df.to_csv(fp_res)
