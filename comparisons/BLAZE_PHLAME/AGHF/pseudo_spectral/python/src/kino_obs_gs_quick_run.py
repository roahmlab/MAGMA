from grid_search_kinova_NMT_barr import run_main_from_parameter_sets_parallel_all
import numpy as np

# IDX_SCENARIOS = [15, 18, 11, 22, 84, 48, 65, 80, 90, 8]

# N_VEC = [5, 7, 9, 11]
# K_VEC = [1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8]
# SMAX_VEC = [1e-1, 1, 10, 100]
# ABS_TOL_VEC = [1e-10]
# REL_TOL_VEC = [1e-10]
# OBS_AVOIDANCE_TAU = [1e-6, 1e-4, 1e-2, 1e-1]
TIMEOUT = 200
MAX_STEPS = 1e8
FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"
# FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_coarse_quickrun_obstacles"
FOLDER_STORE = "/home/cesarch/repos/AGHF/pseudo_spectral/python/kino_coarse_quickrun_1_and_5_obstacles"

NB = 7
J_TYPE = (3 * np.ones(shape=(NB, 1))).astype(dtype=np.double, order='F')
FP_URDF = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
NS_POINTS = int(1e3)
MAX_WORKERS = 25 # CHANGE THIS
METHOD_NAME_VEC = ['cvode']
MINI_PARAMETER_SETS = [
    {
        'N': 7,
        's_max': 10,
        'k': 1000,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
        'method_name': 'cvode',
        'obstacle_avoidance_tau': 1e-2,
    },
    {
        'N': 7,
        's_max': 10,
        'k': 1000,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
        'method_name': 'cvode',
        'obstacle_avoidance_tau': 1e-1,
    },
    {
        'N': 5,
        's_max': 10,
        'k': 100,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
        'method_name': 'cvode',
        'obstacle_avoidance_tau': 1e-2,
    },
    {
        'N': 5,
        's_max': 10,
        'k': 100,
        'abs_tol': 1e-10,
        'rel_tol': 1e-10,
        'method_name': 'cvode',
        'obstacle_avoidance_tau': 1e-1,
    },    
]

NUM_OBSTACLES = 1
IDX_SCENARIOS = list(range(1, 101))
run_main_from_parameter_sets_parallel_all(
    folder_scenarios=FOLDER_SCENARIOS,
    max_steps=MAX_STEPS,
    j_type=J_TYPE,
    fp_urdf=FP_URDF,
    timeout=TIMEOUT,
    ns_points=NS_POINTS,
    max_workers=MAX_WORKERS,
    folder_store=FOLDER_STORE,
    NB=NB,
    mini_parameter_sets=MINI_PARAMETER_SETS,
    idx_scenarios=IDX_SCENARIOS,
    num_obstacles=NUM_OBSTACLES,
    )

NUM_OBSTACLES = 5
run_main_from_parameter_sets_parallel_all(
    folder_scenarios=FOLDER_SCENARIOS,
    max_steps=MAX_STEPS,
    j_type=J_TYPE,
    fp_urdf=FP_URDF,
    timeout=TIMEOUT,
    ns_points=NS_POINTS,
    max_workers=MAX_WORKERS,
    folder_store=FOLDER_STORE,
    NB=NB,
    mini_parameter_sets=MINI_PARAMETER_SETS,
    idx_scenarios=IDX_SCENARIOS,
    num_obstacles=NUM_OBSTACLES,
    )


# for idx_scenario in IDX_SCENARIOS:
#     print("idx scenario: ", idx_scenario)
#     run_main_from_parameter_sets(
#         folder_scenarios=FOLDER_SCENARIOS,
#         n_scenario=idx_scenario,
#         max_steps=MAX_STEPS,
#         j_type=J_TYPE,
#         fp_urdf=FP_URDF,
#         timeout=TIMEOUT,
#         ns_points=NS_POINTS,
#         max_workers=MAX_WORKERS,
#         folder_store=FOLDER_STORE,
#         NB=NB,
#         mini_parameter_sets=MINI_PARAMETER_SETS)