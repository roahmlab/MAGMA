"""
Run grid search on kinova for 1 and 2 obstacles in parallel.
"""

from grid_search_kinova_NMT_barr import run_main_from_parameter_sets_parallel_all
import numpy as np
from itertools import product
import ipdb
import os


TIMEOUT = 200
MAX_STEPS = 1e8

idx_to_folder_fp = {
    1: "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_gs_1_obstacle_all_worlds",
    2: "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_gs_2_obstacle_all_worlds",
    3: "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_gs_3_obstacle_all_worlds",
    4: "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_gs_4_obstacle_all_worlds",
    5: "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_gs_5_obstacle_all_worlds",
}

FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"

NB = 7
J_TYPE = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
FP_URDF = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
NS_POINTS = int(1e3)
MAX_WORKERS = 25 # CHANGE THIS

# PARAMETERS FOR THE GRID SEARCH
# METHOD_NAME = 'cvode'

# DEBUGGING
# N_vec = [5, 7, 11, 13]
# s_max_vec = [1e-1, 1, 10, 50, 100]
# k_vec = [1e2, 1e3, 1e5, 1e7, 1e8]
# abs_rel_tol_vec = [(1e-10, 1e-10), (1e-4, 1e-4)]
# obs_tau_vec = [1e-2, 1e-1, 1]
# DEBUGGING

# DEBUGGING# DEBUGGING# DEBUGGING# DEBUGGING
# N_vec = [5]
# s_max_vec = [1]
# k_vec = [1e8]
# abs_rel_tol_vec = [ (1e-4, 1e-4)]
# obs_tau_vec = [1e-2]
# DEBUGGING# DEBUGGING# DEBUGGING# DEBUGGING

# parameter_sets = []
# # Now we generate the parameter sets
# for N, s_max, k, abs_rel_tol, obs_tau in product(N_vec, s_max_vec, k_vec, abs_rel_tol_vec, obs_tau_vec):
#     curr_param = {
#         'N': N,
#         's_max': s_max,
#         'k': k,
#         'abs_tol': abs_rel_tol[0],
#         'rel_tol': abs_rel_tol[1],
#         'method_name': METHOD_NAME,
#         'obstacle_avoidance_tau': obs_tau,
#     }
#     parameter_sets.append(curr_param)

parameter_sets = [
    {'N': 7, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 5, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 7, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 5, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 11, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 13, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 11, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 13, 's_max': 10, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 11, 's_max': 10, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-01, 'method_name': 'cvode'},
    {'N': 13, 's_max': 10, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-01, 'method_name': 'cvode'},
    {'N': 11, 's_max': 10, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 13, 's_max': 10, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 6, 's_max': 10, 'k': 100000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 7, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 5, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 7, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 5, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 11, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 13, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 11, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 13, 's_max': 100, 'k': 10000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 11, 's_max': 100, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-01, 'method_name': 'cvode'},
    {'N': 13, 's_max': 100, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-01, 'method_name': 'cvode'},
    {'N': 11, 's_max': 100, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-02, 'method_name': 'cvode'},
    {'N': 13, 's_max': 100, 'k': 1000, 'abs_tol': 1e-6, 'rel_tol': 1e-6, 'obstacle_avoidance_tau': 1e-0, 'method_name': 'cvode'}
]




n_param_sets = len(parameter_sets)
print("Number of parameter sets per world: ", len(parameter_sets))

n_cores = 25
time_per_task = 60 # seconds
t_total_world_secs = ( n_param_sets * time_per_task ) / n_cores
t_total_world_hour = t_total_world_secs / 3600
print("time per world hours: ", t_total_world_hour)
# ipdb.set_trace()

OBSTACLES_LIST = [2, 1, 5, 3, 4]

IDX_SCENARIOS = list(range(1, 101))

for n_obstacles in OBSTACLES_LIST:
    for idx_scenario in IDX_SCENARIOS:

        print(f"n_obstacles: {n_obstacles}, idx_scenario: {idx_scenario}")
        fp_folder = idx_to_folder_fp[n_obstacles]
        if not os.path.exists(fp_folder):
            os.makedirs(fp_folder)

        # Runs in parallel
        
        run_main_from_parameter_sets_parallel_all(
            folder_scenarios=FOLDER_SCENARIOS,
            max_steps=MAX_STEPS,
            j_type=J_TYPE,
            fp_urdf=FP_URDF,
            timeout=TIMEOUT,
            ns_points=NS_POINTS,
            max_workers=MAX_WORKERS,
            folder_store=fp_folder,
            NB=NB,
            mini_parameter_sets=parameter_sets,
            idx_scenarios=IDX_SCENARIOS,
            num_obstacles=n_obstacles,
        )       