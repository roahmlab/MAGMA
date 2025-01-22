# Generate the mat file that has q_traj, qd_traj, qdd_traj that will be used by croco and aligator for comparisons
# Time the solution of aghf
# Plots action functional along the way

import os

import pandas as pd
import numpy as np
import ipdb
from scipy.io import loadmat

from ps_aghf.comparison import run_batch_custom_aghf

fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..",
                                        "AGHF_comparisons/urdfs/kinova.urdf" ) )
base_dir = os.path.join(os.path.dirname(__file__), "../../..")
FOLDER_SCENARIOS = os.path.join( base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_constrained_no_obs_xmax/" )

num_repeats = 10

p = 7
s_max = 100
abs_tol = 1e-10
rel_tol = 1e-10
N = 7
c_cons = 50 # for all
k_cons = 100_000 # for all
max_steps = int(1e8)
METHOD_NAME = "cvode"
scenario_name = "kinova_no_obs_scene_1.mat"
fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name)
data_mat = loadmat(fp_scenario)



ipdb.set_trace()