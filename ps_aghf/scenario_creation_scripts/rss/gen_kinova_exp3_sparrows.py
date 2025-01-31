# Create scenarios for box obstacles

import pandas as pd
from scipy.io import loadmat
from scipy.io import savemat
import numpy as np
import ipdb
from ps_aghf.parameter_set import ParameterSetActivated
import os

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/RSS_PHLAME2_scenarios"
folder_name = "kinova_from_aghf_soln_exp3_joint_sphere"
fp_folder = os.path.join(base_dir, rel_path_scenarios, folder_name)

list_pkls = [
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930607232256_5147f5e2-b710-4bb5-b7f1-6f4bad11a58e.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930390072576_89fc1419-2fa2-41b8-8574-823b1295228c.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293931759421952_dc97cbaf-d7e3-43f1-b10b-713fe1299535.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930195155712_ea60307d-2c47-4fc1-8ce4-baccb553d794.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930317519104_7070398d-1bec-4e6b-a1a1-b535ac7d074f.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930303819520_dcff5ef1-49b3-419d-84af-73d89ad46761.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930384510464_1197a5cd-2bfe-45d2-9330-37f742c423f1.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293954451861760_4a0aa6e4-9a53-4daf-8a65-d2d57ad39d8b.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930790005504_4156a5a9-a010-4a6c-98b1-c400d176237d.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738293930475292416_d184ed77-eb27-4a9e-a4a1-f687ae962234.pkl",
]

N = 7
t_ini = -1
t_fin = 1
dt = 1e-2

for fp_pkl in list_pkls:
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
        "x_min": -x_max.reshape(1, -1),
        "u_max": u_max[0] if N == 1 else u_max.reshape(1, -1),
        "u_min": -u_max[0] if N == 1 else -u_max.reshape(1, -1),
        "traj_times_vec": traj_times_vec,
    }

    # ipdb.set_trace() # check obstacle dimension

    # fn_mat = f"kinova_scenario_from_aghf_soln_p={data.pset.p}_N={N}_kinova_no_obs_scene_1.mat"
    fn_mat = f"{data.pset.scenario_name}.mat"
    fp_mat = os.path.join(fp_folder, fn_mat)
    savemat(fp_mat, data_dict)
