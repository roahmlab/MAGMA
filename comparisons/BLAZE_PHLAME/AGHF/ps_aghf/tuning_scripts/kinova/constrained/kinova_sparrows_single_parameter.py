import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat
from itertools import product
import ipdb
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.boxes import Boxes

# File path stuff
base_dir = os.path.abspath( os.path.join(os.path.dirname(__file__), "../../../../") ) # AGHF/
print("base_dir: ", base_dir)
folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/sparrows_scenarios")

# Parameters common to all runs
N = 7
# BUFFER_RADIUS = 0.065
BUFFER_RADIUS = 0.05
joint_spheres = [BUFFER_RADIUS] * N
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-new_obs"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
TIMEOUT = 60 # time in seconds
MAX_WORKERS_SOLVE = 10
MAX_WORKERS_FWD = 10
fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
j_type = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')
TIME_SCALING_FACTOR_VEC = [1.0]

# For forward simulation
DT = 1e-2
THS = [0.05]
T_TOTAL = 2.0
K_P_VEC = [100]
K_V_VEC = [100]
K_CONTROLLER_LIST = list( product(K_P_VEC, K_V_VEC) )
METHOD_INT = "BDF"

# Parameters for the experiment
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [10]
# S_MAX_VEC_2 = [1]
# K_VEC_1 = [1e3]
# K_VEC_2 = [1e4]
# P_VEC = [7]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e6, 1e6, 1e6, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e6, 1e6, None, None, None, 1e6],
# ]

# what we used for scenario 21
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [1]
# S_MAX_VEC_2 = [1]
# K_VEC_1 = [1e4]
# K_VEC_2 = [1e4]
# P_VEC = [7]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e6, 1e6, 1e6, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e6, 1e6, None, None, None, 1e6],
# ]

# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [1]
# S_MAX_VEC_2 = [1]
# K_VEC_1 = [1e4]
# K_VEC_2 = [1e4]
# P_VEC = [7]

# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e6, 1e5, 1e5, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e4, 1e6, None, None, None, 1e6],
# ]

# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [10]
# S_MAX_VEC_2 = [1]
# K_VEC_1 = [1e4]
# K_VEC_2 = [1e4]
# P_VEC = [7]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e5, 1e5, 1e5, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e6, 1e6, None, None, None, 1e6],
# ]

# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [10]
# S_MAX_VEC_2 = [1]

# K_VEC_1 = [1e3]
# K_VEC_2 = [1e4]
# P_VEC = [7]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e6, 1e6, 1e6, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e6, 1e6, None, None, None, 1e6],
# ]


# 60% success, 2 fails are barely (3 and 4 collisions respectively)
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [5]
# S_MAX_VEC_2 = [0.1]

# K_VEC_1 = [1e4]
# K_VEC_2 = [1e4]
# P_VEC = [7]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e6, 1e4, 1e4, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e4, 1e4, None, None, None, 1e6],
# ]



# 60% with reasonable violation of constraints
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [0.1]
# S_MAX_VEC_2 = [0.1]

# K_VEC_1 = [1e3]
# K_VEC_2 = [1e4]
# P_VEC = [12]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e5, 1e5, 1e5, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e5, 1e5, None, None, None, 1e5],
# ]


# 60% and decent constraint satisfaction
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [0.1]
# S_MAX_VEC_2 = [1]

# K_VEC_1 = [1e3]
# K_VEC_2 = [1e4]
# P_VEC = [12]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e5, 1e5, 1e5, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e5, 1e5, None, None, None, 1e5],
# ]

# 50% but good other constraint satisfaciton
# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [0.1]
# S_MAX_VEC_2 = [0.1]

# K_VEC_1 = [1e4]
# K_VEC_2 = [1e4]
# P_VEC = [12]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e4, 1e4, 1e4, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e4, 1e4, None, None, None, 1e4],
# ]

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [0.5]
S_MAX_VEC_1 = [0.5]
S_MAX_VEC_2 = [0.5]

K_VEC_1 = [1e4]
K_VEC_2 = [1e4]
P_VEC = [12]
C_CONS_VEC_ph1 = [
    [200, 200, 200, None, None, None, None],
]

K_CONS_VEC_ph1 = [
    [1e5, 1e4, 1e4, None, None, None, None],
]

C_CONS_VEC_ph2 = [
    [None, 200, 200, None, None, None, 200],
]

K_CONS_VEC_ph2 = [
    [None, 1e4, 1e4, None, None, None, 1e5],
]

# ABS_TOL_VEC = [1e-4]
# REL_TOL_VEC = [1e-4]
# STOPPING_CRITERIA = "u_sq"
# S_MAX_VEC_1 = [2]
# S_MAX_VEC_2 = [10]
# K_VEC_1 = [1e3]
# K_VEC_2 = [1e4]
# P_VEC = [7]
# C_CONS_VEC_ph1 = [
#     [200, 200, 200, None, None, None, None],
# ]

# K_CONS_VEC_ph1 = [
#     [1e6, 1e5, 1e5, None, None, None, None],
# ]

# C_CONS_VEC_ph2 = [
#     [None, 200, 200, None, None, None, 200],
# ]

# K_CONS_VEC_ph2 = [
#     [None, 1e6, 1e6, None, None, None, 1e6],
# ]



# Scenario stuff
indices = [2, 3, 4, 5, 16, 17, 18, 19, 20, 21]
# indices = [15]
# index_to_scenario_name= {ii: f"scene_{str(ii).zfill(3)}" for ii in range(1, 15)}

# Position constraints
joints_limit_lower = (2 * np.pi / 360) * np.array([-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19])
joints_limit_upper = (2 * np.pi / 360) * np.array([1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19])
# Velocity constraints
velocity_limit_lower = (2 * np.pi / 360) * np.array([-100, -100, -100, -100, -180, -180, -180])
velocity_limit_upper = (2 * np.pi / 360) * np.array([100, 100, 100, 100, 180, 180, 180])
# State constraints
x_min = np.concatenate((joints_limit_lower, velocity_limit_lower)).astype(dtype=np.double, order='F')
x_max = np.concatenate((joints_limit_upper, velocity_limit_upper)).astype(dtype=np.double, order='F')
# Input constraints
u_min = np.array([-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4]).astype(dtype=np.double, order='F') 
u_max = np.array([56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4]).astype(dtype=np.double, order='F')

###########################################################################
# FN_FOLDER = "kinova_sparrows_sph1_ph1_box_ph2_joint_spheres"
FN_FOLDER = "kinova_single_scenario_single_parameter"
###########################################################################

base_path_store = os.path.join(base_dir, "ps_aghf/storage/")

FP_FOLDER_STORE = os.path.join(base_path_store, FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
FP_FOLDER_OUTPUT = os.path.join(base_path_store, FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"
FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"

# for post processing
FP_FOLDER_INPUT = os.path.join(base_path_store, FN_FOLDER)
FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
FP_FOLDER_PICKLES = FP_FOLDER_INPUT


def main():
    cleanup_folder(FP_FOLDER_STORE)
    all_psets_ph1 = []
    all_psets_ph2 = []
    for index in indices:
        # scenario_name = index_to_scenario_name[index]
        scenario_name = f"scene_{str(index).zfill(3)}"
        
        # fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
        fp_scene = os.path.join(folder_scenarios, f'{folder_scenarios}/scene_{str(index).zfill(3)}.csv') # Zero-pad scenario_idx to 3 digits
        # fp_spheres = f'{FOLDER_SCENARIOS}/sph_approx_sc_{index}.mat'
        
        boxes = Boxes.from_fp(fp_scene, buffer_radius=BUFFER_RADIUS)
        obs_mat_values_spheres = boxes.get_sphere_over_approximation().astype(dtype=np.double, order='F')
        # obs_mat_values_spheres = boxes.get_sphere_over_approximation().T.reshape(-1,4).astype(dtype=np.double, order='F')
        q_start = boxes.q_start.reshape(7)
        q_end = boxes.q_goal.reshape(7)
        qd_start = boxes.q_start * 0.0
        qd_end = boxes.q_start * 0.0
        X0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F').reshape(-1, 1)
        Xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F').reshape(-1, 1)

        curr_psets_ph1 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC_1, k_v=K_VEC_1, abs_tol_v=ABS_TOL_VEC, 
                                             rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
                                             max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
                                             N=N, j_type=j_type, fp_urdf=fp_urdf, X0=X0, Xf=Xf, q_traj=None,
                                             x_max_lower= x_min,
                                             x_max_upper= x_max, 
                                             u_max_lower= u_min, 
                                             u_max_upper= u_max,
                                             c_cons_v=C_CONS_VEC_ph1, 
                                             k_cons_v=K_CONS_VEC_ph1, 
                                             obs_mat=obs_mat_values_spheres,
                                             class_cons=ParameterSetActivated,
                                             time_scaling_factor_v=TIME_SCALING_FACTOR_VEC,
                                             joint_spheres=joint_spheres)
        
        curr_psets_ph2 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC_2, k_v=K_VEC_2, abs_tol_v=ABS_TOL_VEC, 
                                             rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
                                             max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
                                             N=N, j_type=j_type, fp_urdf=fp_urdf, X0=X0, Xf=Xf, q_traj=None,
                                             x_max_lower= x_min,
                                             x_max_upper= x_max, 
                                             u_max_lower= u_min, 
                                             u_max_upper= u_max,
                                             c_cons_v=C_CONS_VEC_ph2, 
                                             k_cons_v=K_CONS_VEC_ph2, 
                                             class_cons=ParameterSetActivated,
                                             time_scaling_factor_v=TIME_SCALING_FACTOR_VEC, boxes=boxes,
                                             joint_spheres=joint_spheres)
        all_psets_ph1 += curr_psets_ph1
        all_psets_ph2 += curr_psets_ph2
    
    print("number of cases for phase1: ", len(all_psets_ph1))
    print("number of cases for phase2: ", len(all_psets_ph2))
    # ipdb.set_trace()


    experiment = Experiment(parameter_sets_ph1=all_psets_ph1, parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=int(MAX_WORKERS_SOLVE), debug=False, skip_ph1=False, force_ph2=True)
    
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")
    
    N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=folder_scenarios, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating")    

if __name__ == "__main__":
    main()