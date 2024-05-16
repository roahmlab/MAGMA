import os
from scipy.io import loadmat
from scipy.io import savemat
import numpy as np
from aghf.pde import generate_ic_from_q_traj
from utils.cheb import get_chebnodes_Ds
import ipdb
from utils.extra import load_from_pickle



# from grid_search_kinova_NMT_barr import generate_collision_free_ps_values



"""
While running the grid search for the kinova arm for multiple worlds we found
that some tasks because of an error in pinocchio. We suspect that this might be 
due to the initial PS-Values colliding with an obstacle and thus making the RHS
blow up.
"""

FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"
FOLDER_DATA = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_coarse_quickrun_obstacles"
N_OBS_TO_WORLD = {
    8: 'world_15.mat',
    9: 'world_18.mat',
    6: 'world_11.mat',
    7: 'world_22.mat',
    10: 'world_84.mat',
    11: 'world_48.mat',
    12: 'world_65.mat',
    14: 'world_80.mat',
    13: 'world_90.mat',
    5: 'world_8.mat'}

N_OBS_TO_SCENARIO_IDX = {
    8: 15,
    9: 18,
    6: 11,
    7: 22,
    10: 84,
    11: 48,
    12: 65,
    14: 80,
    13: 90,
    5: 8
}

# Parameters of the run that failed because of pinocchio
N = 7
k = 100
scenario_idx = 11 # Change this 

# Load initial and final condition from the trajectory bohao generated in trail
# call `generate_collision_free_ps_values` from grid_search_kinova_NMT_barr to generated
# the ps values that where interpolated
# store ps_values, NB, N, chebnodes so that I can plot them in matlab.

# fn_world = f"world_{scenario_idx}.mat"
# fn_trail = f"trail_{scenario_idx}.mat"

# fp_world = os.path.join(FOLDER_SCENARIOS, fn_world)
# fp_trail = os.path.join(FOLDER_SCENARIOS, fn_trail)

# data_world = loadmat(fp_world)
# data_trail = loadmat(fp_trail)

# chebnodes, D, D2 = get_chebnodes_Ds(N)

fn_pickle_1 = "t_solve:6.062082052230835-N:5-s_max:10-k:100-abs_tol:1e-10-rel_tol:1e-10-method_name:cvode-datetime:2021-01-31 15:39:49.791.pkl"
fn_pickle_2 = "t_solve:23.49614930152893-N:7-s_max:10-k:1000-abs_tol:1e-10-rel_tol:1e-10-method_name:cvode-datetime:2021-01-31 15:39:23.658.pkl"
fp_p1 = os.path.join(FOLDER_DATA, fn_pickle_1)
fp_p2 = os.path.join(FOLDER_DATA, fn_pickle_2)

data_1 = load_from_pickle(fp_p1)
data_2 = load_from_pickle(fp_p2)

# data_1 corresponds to 6 obstacles
data_matlab = {
    'n_obstacles': data_1['n_obstacles'],
    'obstacles': data_1['obstacles'],
    'NB': data_1['NB'],
    'aps_ini': data_1['sol'][0, :].squeeze(),
    'aps_sol': data_1['sol'][-1, :].squeeze(),
    'N': data_1['N'],
    'x0': data_1['x0'],
    'xf': data_1['xf'],
}

savemat('kino_obs_world_6.mat', data_matlab)

ipdb.set_trace()
