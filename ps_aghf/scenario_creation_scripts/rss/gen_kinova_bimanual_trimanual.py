# Given a pickle containing the result for AGHF we generate a .mat file that contains
# the data necessary to run croco and aligator on the same initial condition

import pandas as pd
from scipy.io import loadmat
from scipy.io import savemat
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetActivated
import os

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/RSS_PHLAME2_scenarios"
folder_name = "kinova_from_aghf_soln_EXP1"
fp_folder = os.path.join(base_dir, rel_path_scenarios, folder_name)




N_to_fp_pkl = {
    7: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_21/paper_parallel_kinova_ph2_min_acc/name=1737568372802315008_aa2a383b-4afa-4f6b-b09b-a4c6ec18fae4.pkl",
    14: "/mnt/ws-frb/projects/PHLAME/RSS_presolve_1_30/paper_kinova_bimanual/name=1738271480876011008_3e55b103-c42a-4ea0-9aad-93b2f8bfb66f.pkl",
    21: "/mnt/ws-frb/projects/PHLAME/RSS_presolve_1_30/paper_kinova_trimanual/name=1738271506057533696_b6abbc31-c7a3-45a8-9731-620afb0d24c1.pkl",
}

t_ini = -1
t_fin = 1
dt = 1e-2

# Note this code doesn't consider the case where the trajectory is not between -1 and 1
for N, fp_pkl in N_to_fp_pkl.items():
    data = pd.read_pickle(fp_pkl)
    
    cheb_time = np.arange(t_ini, t_fin + dt, dt) # traj_times_vec

    q_traj, qd_traj, qdd_traj = data.pset.get_q_qd_qdd(data.pset.init_ps_values, cheb_time)
    
    # create time vector that always starts at 0
    t_total = abs(t_fin - t_ini)
    traj_times_vec = np.arange(0, t_total + dt, dt)
    
    x_max = data.pset.x_upper_state
    u_max = data.pset.u_upper_input
    data_dict = {
        "q_traj": q_traj,
        "qd_traj": qd_traj,
        "qdd_traj": qdd_traj,
        "qd_start": qd_traj[0, :][0] if N == 1 else qd_traj[0, :].reshape(-1, 1),
        "qd_end": qd_traj[-1, :][0] if N == 1 else qd_traj[-1, :].reshape(-1, 1),
        "x_max": x_max.reshape(1, -1),
        "u_max": u_max[0] if N == 1 else u_max.reshape(1, -1),
        "traj_times_vec": traj_times_vec,
    }
    fn_mat = f"kinova_scenario_from_aghf_soln_p={data.pset.p}_N={N}_kinova_no_obs_scene_1.mat"
    fp_mat = os.path.join(fp_folder, fn_mat)
    savemat(fp_mat, data_dict)

