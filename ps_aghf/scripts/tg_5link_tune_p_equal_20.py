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
FN_FOLDER = "5pend_p_equals_20"
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)

FN_FOLDER_OUTPUT = "5_pend_p_equal_20_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)

FN_TABLE = "result_5_pend_p_equal_20.csv"
FN_ALL = "result_5_pend_p_equal_20_all.pkl"
MAX_WORKERS = 18

def main():
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, 1e-2)
    df = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)
    ipdb.set_trace()

if __name__ == "__main__":
    main()
    