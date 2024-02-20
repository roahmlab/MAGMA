import ipdb
import numpy as np
import matplotlib.pyplot as plt
import os
import unittest

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing

# Generates the table
FN_FOLDER = "1_5_pend_gs_BIG"
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)

FN_FOLDER_OUTPUT = "1_5_pend_BIG_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)

FN_CSV = "result_1_5_pend_big.csv"
FN_ALL = "result_1_5_pend_big_all.pkl"
def main():
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, 1e-2)
    df, df_all = pp.run(FN_CSV, FN_ALL)
    # ipdb.set_trace()

if __name__ == "__main__":
    main()