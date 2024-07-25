import numpy as np
import math
import os
import ipdb
import matplotlib.pyplot as plt
import pandas as pd
from itertools import product
from scipy.io import loadmat
import multiprocessing as mp
from pebble import ProcessPool
from itertools import product
import multiprocessing as mp

from croco_wrapper.grid_search import GridSearch

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import cleanup_folder

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" ) )
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
MAX_WORKERS_SOLVE = mp.cpu_count()# because it seems like crocoddyl is not thread/multiprocess safe
T_TOTAL = 2.0

# Real run
TIMEOUT = 60 * 5
K_CONTROLLER_VEC = [0.0, 0.1, 1.0, 10.0]
WEIGHT_U_VEC = [1e-4, 1e-3, 1e-2]
WEIGHT_X_VEC = [1e-4, 1e-2, 0.0, 1]
WEIGHT_XF_VEC = [1e-4, 1.0, 10]
DT_VEC = [1e-2, 1e-3, 1e-4]
WEIGHT_OBS_VEC = [None]
ALPHA_LOG_VEC = [None]
SCENARIO_NAMES = ["scenario_step", "scenario_wave", "scenario_stretch", "scenario_kick"]

# Test run
# TIMEOUT = 5
# K_CONTROLLER_VEC = [0.1, 10.0]
# WEIGHT_U_VEC = [1e-4]
# WEIGHT_X_VEC = [1, 1e-4]
# WEIGHT_XF_VEC = [1e-4]
# DT_VEC = [1e-3]
# WEIGHT_OBS_VEC = [None]
# ALPHA_LOG_VEC = [None]
# SCENARIO_NAMES = ["scenario_step"]

FRAME_NAMES = ['left_toe_roll', 'left_toe_pitch', 'left_tarsus', 'left_knee', 'left_hip_pitch', 
               'left_hip_yaw', 'left_hip_roll', 'left_shoulder_roll', 'left_shoulder_pitch', 
               'left_shoulder_yaw', 'left_elbow', 'right_hip_roll', 'right_hip_yaw', 'right_hip_pitch', 
               'right_knee', 'right_tarsus', 'right_toe_pitch', 'right_toe_roll', 'right_shoulder_roll',
               'right_shoulder_pitch', 'right_shoulder_yaw', 'right_elbow']

FN_FOLDER_STORE = "digit_wave_step_stretch_kick"
FP_FOLDER_STORE = os.path.abspath( os.path.join( os.getcwd(), "storage", FN_FOLDER_STORE))
ROBOT_NAME = "digit_pinned"
DT_INTEGRATION = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
METHOD_IVP = "BDF"
MAX_WORKERS_FWD = mp.cpu_count()

gs = GridSearch(folder_scenarios=FOLDER_SCENARIOS, fp_urdf=FP_URDF, timeout=TIMEOUT, 
                max_workers_solve=MAX_WORKERS_SOLVE, scenario_names=SCENARIO_NAMES,
                k_cont_vec=K_CONTROLLER_VEC, weight_u_vec=WEIGHT_U_VEC, weight_x_vec=WEIGHT_X_VEC, 
                weight_xf_vec=WEIGHT_XF_VEC, weight_obs_vec=WEIGHT_OBS_VEC, alpha_log_vec=ALPHA_LOG_VEC, 
                dt_vec=DT_VEC, t_total=T_TOTAL, frame_names=FRAME_NAMES, fp_folder_store=FP_FOLDER_STORE,
                robot_name=ROBOT_NAME, dt_integration=DT_INTEGRATION, ths=THS, max_workers_fwd=MAX_WORKERS_FWD,
                method_ivp=METHOD_IVP, N=len(FRAME_NAMES))

print("MAX_WORKERS_SOLVE: ", MAX_WORKERS_SOLVE)

print("Start GS")
gs.run_gs()

print("Start fwd sim")
gs.run_fwd_sim_all(parallel=True)

print("Start create df")
gs.create_result_df()



