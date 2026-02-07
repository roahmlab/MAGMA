# Create scenario for exp2 kinova arm with obstacles
# Consider the timescaling

import pandas as pd
from scipy.io import loadmat
from scipy.io import savemat
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetActivated
import os
import ipdb

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/ijrr_scenarios"
folder_name = "exp2_scenarios"
fp_folder = os.path.join(base_dir, rel_path_scenarios, folder_name)

list_pkls = [
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475078929353216_c4441bda-5c78-4154-8418-e9a593228110.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079033592576_a8ce630d-5fe0-4a89-a1b1-065b246834dc.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079096236288_8d574c21-90e1-4b8e-8d7f-63c71e1ea294.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079187464448_fa4b313d-43a5-4850-9139-99cc43dd3d28.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079264828672_8b6bdb7c-de89-4324-a89d-745cc1b3ecb6.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079276274688_1bab62b8-e887-43ac-a0bb-100fcf290290.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079300467456_ac2aa5ee-2c22-4706-8e92-f851079080c5.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079356823296_34f5b789-4ef1-47d0-80c3-f21917705dd7.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079458246912_11994e60-29a7-4b19-9bb5-0b271e892397.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079472890112_d9b77774-59ec-4e93-9ac2-c41e3ff081d7.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079588845568_beb1f6f2-f97e-4748-91aa-28e5197babf6.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079602103040_96d860cf-64ee-4355-a505-185c87ced947.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079619280896_303f7dcd-8121-44e7-8fae-74097864e531.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079636417024_56520145-30a4-4a0a-b0e6-8f9b90f0da06.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475079981490688_e1211d4d-6672-4980-8d47-813fd603e472.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475080088617984_66c7367e-9807-4b22-8162-4225c3858bf2.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475080449021952_90081104-c0a0-4f59-8900-63ff17fa8d4d.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475080498608640_98a6f8a3-bf6d-4668-b159-597d303d3b46.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475080631135744_3c55f107-760c-427b-b7a3-bccacdafbc0f.pkl",
    "/mnt/ws-frb/projects/PHLAME/ijrr_exp_manual_tune_v2/rss_kinova_timing_exp2_repeat=0/name=1756475081039766784_7870438c-43e7-4902-88e5-cd87113960e8.pkl",
]

N = 7
t_ini = -1
t_fin = 1
dt = 1e-2

# NOTE: hardcoding the time scaling
t_scaling = 2.0

for fp_pkl in list_pkls:
    data = pd.read_pickle(fp_pkl)
    cheb_time = np.arange(t_ini, t_fin + dt, dt) # traj_times_vec
    q_traj, qd_traj, qdd_traj = data.pset.get_q_qd_qdd(data.pset.init_ps_values, cheb_time)    
    qdd_traj_scaled = (1/t_scaling) * qdd_traj

    traj_times_vec = t_scaling * cheb_time + np.min(cheb_time * t_scaling)

    x_max = data.pset.x_upper_state
    u_max = data.pset.u_upper_input

    data_dict = {
        "q_traj": q_traj,
        "qd_traj": qd_traj,
        "qdd_traj": qdd_traj,
        "qd_start": qd_traj[0, :][0] if N == 1 else qd_traj[0, :].reshape(-1, 1),
        "qd_end": qd_traj[-1, :][0] if N == 1 else qd_traj[-1, :].reshape(-1, 1),
        "x_max": x_max.reshape(1, -1),
        "x_min": -x_max.reshape(1, -1),
        "u_max": u_max[0] if N == 1 else u_max.reshape(1, -1),
        "u_min": -u_max[0] if N == 1 else -u_max.reshape(1, -1),
        "traj_times_vec": traj_times_vec,
        "obs_mat_values": data.pset.obs_mat.T, # Make sure this works well in aligator
    }
    fn_mat = f"{data.pset.scenario_name}_from_aghf.mat"
    fp_mat = os.path.join(fp_folder, fn_mat)
    savemat(fp_mat, data_dict)

    # ipdb.set_trace()
