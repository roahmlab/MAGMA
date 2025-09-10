"""
For an unknown reason the u^2 from crocoddyl solution is 100x the u^2 of the real u. The real u is the u applied by 
the controller which is formed by u_real = u_sol - k_pos * err_pos - k_vel * err_vel

"""

import os
import numpy as np
from scipy.io import loadmat
import pandas as pd
import ipdb
import matplotlib.pyplot as plt
from croco_wrapper.fwd_sim import run_fwd_simulation_controller
import math


fp_mat = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/digit_wave_step_stretch_kick/kinova_constrained_id=284-sc_idx=scenario_step-k_cont=10.0-weight_x=0.01-weight_u=0.0001-weight_xf=10-w_obs=None-w_obs_fin=Nonealpha_log-=None-dt=0.0001-robot_name=digit_pinneddata_m.mat"
fp_pkl = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/digit_wave_step_stretch_kick/kinova_constrained_id=284-sc_idx=scenario_step-k_cont=10.0-weight_x=0.01-weight_u=0.0001-weight_xf=10-w_obs=None-w_obs_fin=Nonealpha_log-=None-dt=0.0001-robot_name=digit_pinneddata_soln.pkl"

data_mat = loadmat(fp_mat)
data_pkl = pd.read_pickle(fp_pkl)

U = data_pkl['U']
X = data_pkl['X']

# for the forward simulation
dt_sim = 1e-2
dt_croco = 1e-4
k_controller = 10
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
X0 = X[0, :]
t_total = 2.0
t_eval_fwd = np.arange(0.0, t_total + dt_sim, dt_sim)
num_times = math.ceil(t_total / dt_croco)

solution, u_sq_real = run_fwd_simulation_controller(U, X, k_controller, k_controller, fp_urdf, dt_sim, dt_croco, t_total, num_times, X0, method_ivp='BDF')
ipdb.set_trace()
