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
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314613485805824_b0e32f9a-49ca-4519-96ba-14a877a6f6ca.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314612737941760_48c68020-0a8b-483d-8565-ea4332ac284f.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314613590906112_16c788f1-2196-49bd-9202-cd835bf4b2c5.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314614463171584_281a5722-1b42-4a51-8e20-e8bcbe652d76.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314613895893760_2dd2c771-fc41-4403-b568-8903437e7e46.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314613206029824_297e1a91-9783-4934-99a7-44f20e1b06dc.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314614201647104_99770214-b76f-4db3-8baf-1b36af2d5e84.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314613279535104_4c9a029c-090b-4ae8-ad55-0e095f08345f.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314613793329664_e3c84175-32c8-4020-8b79-4d767f1f8543.pkl",
    "/home/cesarramos/repos/AGHF/ps_aghf/storage/kinova_single_scenario_single_parameter/name=1738314612645223936_1e066fa4-4b3a-401a-9cf9-15fb4a5ac3ab.pkl",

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
