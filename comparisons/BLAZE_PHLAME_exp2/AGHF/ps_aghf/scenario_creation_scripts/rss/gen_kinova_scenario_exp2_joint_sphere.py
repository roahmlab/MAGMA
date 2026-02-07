# Create scenario for exp2 kinova arm with obstacles

import pandas as pd
from scipy.io import loadmat
from scipy.io import savemat
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetActivated
import os

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/RSS_PHLAME2_scenarios"
folder_name = "kinova_from_aghf_soln_exp2_joint_sphere"
fp_folder = os.path.join(base_dir, rel_path_scenarios, folder_name)

list_pkls = [
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189196265560576_884eb429-7514-4545-86ad-fc75084a66cc.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189196589694720_9a26bdf1-aa6b-4ecd-ac85-4860df1dc6eb.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189192903365120_ce1f536a-8414-4372-9783-f495c67a2780.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189194889514496_696c0f19-e58e-4c13-8af0-b0dcba993cbc.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189195696802048_07f89804-bfa4-47a1-95d7-e3d99933b69d.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189198646532608_c4165494-5565-4e9e-9452-4170310b56fb.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189195761455872_b5cfc0bc-46c6-495f-820a-8879f4a13e76.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189193029372160_6ff89387-c891-4c1e-abdb-3c5d2c1d3c90.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189193684298752_77f6767a-e343-4374-8365-88e2b5793519.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189195086378752_e544666c-b33b-42c6-8764-ca4388d9f31f.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189195127634176_741b6d2d-ce4f-42f7-976b-ce4b7122a53d.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189196283969536_89390afa-a034-4642-abdb-e37c7520f548.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189202569678592_42e28949-83fd-42d9-910d-254c5ca3e49e.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189193985218560_9545d503-71a5-4508-8b71-5bd955d7903f.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189194818134272_8693e3be-7512-46d4-ad03-667b1e1614aa.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189195214905088_c44c8720-c4f2-4d80-aca5-0bc904e03347.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189195726213632_1134e6b4-813b-40fd-9fa4-9f3de15c6c67.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189194560539648_57b6e210-ed6f-4f44-b037-ff6874a2118b.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189196979482624_89f8fc86-d6cc-44cd-8bda-fd6e5be702b0.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_exp2_phase1_phase2/paper_parallel_kinova_ph12_p7_all_joint_sphere/name=1738189201708730880_a056f689-dc60-4d76-8ce7-a29b2e8d4397.pkl", 
]
N = 7
t_ini = -1
t_fin = 1
dt = 1e-2

for fp_pkl in list_pkls:
    data = pd.read_pickle(fp_pkl)
    cheb_time = np.arange(t_ini, t_fin + dt, dt) # traj_times_vec
    q_traj, qd_traj, qdd_traj = data.pset.get_q_qd_qdd(data.pset.init_ps_values, cheb_time)

    ipdb.set_trace()
    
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
        "x_min": -x_max.reshape(1, -1),
        "u_max": u_max[0] if N == 1 else u_max.reshape(1, -1),
        "u_min": -u_max[0] if N == 1 else -u_max.reshape(1, -1),
        "traj_times_vec": traj_times_vec,
        "obs_mat_values": data.pset.obs_mat.T,
    }

    # ipdb.set_trace() # check obstacle dimension

    # fn_mat = f"kinova_scenario_from_aghf_soln_p={data.pset.p}_N={N}_kinova_no_obs_scene_1.mat"
    fn_mat = f"{data.pset.scenario_name}_from_aghf.mat"
    fp_mat = os.path.join(fp_folder, fn_mat)
    savemat(fp_mat, data_dict)












