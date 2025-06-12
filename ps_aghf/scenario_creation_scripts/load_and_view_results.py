from ps_aghf.plotting import plot_single_state
from ps_aghf.utils import load_from_pickle
from ps_aghf.result import ResultBase
from ps_aghf.aghf import PostAghf

import ipdb
import matplotlib.pyplot as plt
import numpy as np
import os

# FOLDER_PATH = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_1_5_swingup_state_constraints_gs"
FOLDER_PATH = "../../AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_constrained_obs_results"
FN = '1737745580609345280_3b43d911-ae32-47e3-8254-b539ba29d403-k_p=100-k_v=100.pkl'


# FN = 'name=grid-search-pendulum-1-to-5-LINKS-state-constraint-p=11-s_max=100-k=100000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=5-t_solve=18.417543172836304-fn_urdf=pen-5.urdf.pkl'

# fp = os.path.join(os.getcwd(), f"storage/aug_1_5_swingup_gs/{fn}")
fp = os.path.join(FOLDER_PATH, FN)
result = load_from_pickle(fp) # returns a ResultBase instance