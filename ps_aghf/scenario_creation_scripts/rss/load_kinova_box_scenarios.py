# import aghf_pybind
from ps_aghf.cheb import Cheb
from ps_aghf.utils import load_csv_obs_scenario
# from ps_aghf.aghf import Aghf

import math

from ipdb import set_trace
import numpy as np
import matplotlib.pyplot as plt
import os
import pinocchio as pin
from scipy.io import savemat, loadmat

p = 11
N = 7

scenario_idx = 3

base_dir  = os.path.join(os.path.dirname(__file__), "..","..")

folder_scenarios = os.path.abspath( os.path.join( base_dir, "../AGHF_comparisons/sparrows_scenarios" ) )
fp_urdf = os.path.abspath( os.path.join( base_dir, "urdfs/kinova-gen3/kinova.urdf" ) )
fp_scene = f'{folder_scenarios}/scene_{str(scenario_idx).zfill(3)}.csv' # Zero-pad scenario_idx to 3 digits

qstart, qgoal, obstacle_centers, obstacle_dimensions, obstacle_rotations, n_obs = load_csv_obs_scenario(fp_scene)

import pdb; pdb.set_trace()




