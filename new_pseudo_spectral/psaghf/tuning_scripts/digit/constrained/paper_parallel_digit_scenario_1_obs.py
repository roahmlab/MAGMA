import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat

from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
STOPPING_CRITERIA = "u_sq"
N = 22

S_MAX_VEC = [1e-4, 1e-3, 1e-2, 1e-1, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 20]
K_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10]
P_VEC = [5, 6, 7, 8, 9, 10, 15, 20]
C_CONS_VEC = [1, 50, 200]
K_CONS_VEC = [1e5, 1e6, 1e7, 1e8, 1e9, 1e10]