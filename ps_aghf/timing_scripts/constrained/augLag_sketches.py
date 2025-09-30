from scipy.io import loadmat
from scipy.integrate import solve_ivp
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import ipdb
from ps_aghf.experiment import Experiment
from ps_aghf.parameter_set import ParameterSetActivatedCompositeALM
from ps_aghf.aghf import PostAghf
from ps_aghf.fwd_simulation import ode_fwd_integrate
from ps_aghf.fwd_simulation import get_u_curr
import cProfile
import pstats
from pstats import SortKey
from itertools import product
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.utils import cleanup_folder

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
folder_scenarios = os.path.join(base_dir, "AGHF_comparisons/sparrows_scenarios")

base_storage = "/mnt/ws-frb/projects/PHLAME/RSS_timing_ALM"

# Parameters common to all runs
N = 7
BUFFER_RADIUS = 0.05
joint_spheres = [BUFFER_RADIUS] * N
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-ALM"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
TIMEOUT = 60 # time in seconds
MAX_WORKERS_SOLVE = 1
MAX_WORKERS_FWD = 20
fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
j_type = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')
TIME_SCALING_FACTOR_VEC = [1.0]

# For forward simulation
DT = 1e-2
THS = [0.05]
T_TOTAL = 2.0
K_P_VEC = [100]
K_V_VEC = [100]
K_CONTROLLER_LIST = list(product(K_P_VEC, K_V_VEC))
METHOD_INT = "BDF"

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
STOPPING_CRITERIA = "u_sq"
S_MAX_VEC_1 = [0.5]
K_VEC_1 = [1e4]
P_VEC = [12]

# ALM constraint parameters
c_cons = 1e3
k_cons_obs = 1e4
k_cons_state = 1e4
k_cons_input = 1e4

indices = [2, 3, 4, 5, 16, 17, 18, 19, 20, 21]
n_repeats = 1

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

for ii in range(n_repeats):
    # ########################################################################
    FN_FOLDER = f"rss_kinova_alm_timing_exp_repeat={ii}"
    # ########################################################################
    
    FP_FOLDER_STORE = os.path.join(base_storage, FN_FOLDER)

    FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
    FP_FOLDER_OUTPUT = os.path.join(base_storage, FN_FOLDER_OUTPUT)
    FN_TABLE = "result_" + FN_FOLDER + ".csv"
    FN_ALL = "result_" + FN_FOLDER + "_all.csv"
    FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
    # for post processing
    FP_FOLDER_INPUT = os.path.join(base_storage, FN_FOLDER)

    FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
    FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
    FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
    FP_FOLDER_PICKLES = FP_FOLDER_INPUT

    # Clean up folder
    cleanup_folder(FP_FOLDER_STORE)
    all_psets_ph2 = []
    
    for index in indices:
        scenario_name = f"scene_{str(index).zfill(3)}"
        
        # For now, create dummy start/end configurations - replace with actual scenario data
        q_start = np.zeros(7)  # Replace with actual start configuration from scenario
        q_end = np.ones(7) * 0.5  # Replace with actual goal configuration from scenario
        qd_start = np.zeros(7)
        qd_end = np.zeros(7)
        X0 = np.concatenate((q_start, qd_start)).astype(dtype=np.double, order='F').reshape(-1, 1)
        Xf = np.concatenate((q_end, qd_end)).astype(dtype=np.double, order='F').reshape(-1, 1)

        # Define constraints for ALM approach
        constraint_list = [
            {
                "type": "state",
                "x_lower": x_min.reshape(-1, 1),
                "x_upper": x_max.reshape(-1, 1),
                "c_cons": c_cons,
                "k_cons": k_cons_state
            },
            {
                "type": "input",
                "u_lower": u_min.reshape(-1, 1),
                "u_upper": u_max.reshape(-1, 1),
                "c_cons": c_cons,
                "k_cons": k_cons_input
            }
            # Add obstacle constraints here when ready
        ]

        for p in P_VEC:
            for s_max in S_MAX_VEC_1:
                for k in K_VEC_1:
                    for abs_tol in ABS_TOL_VEC:
                        for rel_tol in REL_TOL_VEC:
                            pset = ParameterSetActivatedCompositeALM(
                                p=p, N=N, X0=X0, Xf=Xf, name=f"{RUN_NAME}_{scenario_name}", 
                                s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, 
                                method_name=METHOD_NAME, max_steps=MAX_STEPS, ns_points=NS_POINTS, 
                                j_type=j_type, fp_urdf=fp_urdf,
                                constraint_list=constraint_list
                            )
                            all_psets_ph2.append(pset)
        
    experiment = Experiment(parameter_sets_ph2=all_psets_ph2, timeout=TIMEOUT, 
                          print_debug=PRINT_DEBUG, folder_store=FP_FOLDER_STORE)
    
    # Run ALM optimization for each parameter set
    for pset in all_psets_ph2:
        result_states, result_multipliers = experiment.run_ALM(pset, mode="ALM", 
                                                             use_jacobian=False, 
                                                             return_separate_results=True)
    
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")
    
    N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, 
                                    T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, 
                                    fp_folder_scenarios=folder_scenarios, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating")