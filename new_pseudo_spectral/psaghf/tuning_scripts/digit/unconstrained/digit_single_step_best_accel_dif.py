"""
This script is based on `tune_single_step_digit.py`. We use the partial results  from there to select the stopping criteria based on the best acceleration difference.
"""

import ipdb
import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess


STOPPING_CRITERIA = "acc_diff"
FN_FOLDER = "digit_single_step_tune"
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "acc_diff_selection_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)
DT = 1e-2
MAX_WORKERS = mp.cpu_count() - 20 # for particles
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"

FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )

# For forward simulation
FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
DT = 1e-2
THS = [0.05, 0.1]
T_TOTAL = 2.0
K_CONTROLLER_LIST = [0, 0.1, 1, 10]
FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = os.path.join( os.getcwd(), "storage/", "digit_single_step_tune_fwd_sim_acc_diff")
N_to_fp_urdf = {22: FP_URDF}
FP_FOLDER_PICKLES = FP_FOLDER_INPUT

cleanup_folder(FP_FOLDER_FWD_STORE)

def main():
    print("starting postprocessing")
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT, stopping_criteria=STOPPING_CRITERIA)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)
    print("finished postprocessing")

    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE)
    pp_fwd.run(MAX_WORKERS)
    print("finished forward simulating")

main()