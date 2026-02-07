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
folder_name = "kinova_from_aghf_soln_exp2"
fp_folder = os.path.join(base_dir, rel_path_scenarios, folder_name)

list_pkls = [
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568545647360_69a934d4-5676-4d35-a0c4-eca8de791b9e.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568744603136_28496e0a-c0ac-41cd-9d3d-1cf720bbe011.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568422366464_6b1e5cc2-44be-41e0-9a9f-1a5e670d007b.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742569136811520_4c488ba0-6949-4b07-8acd-4745c7569ecb.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568350543360_81b90af1-6cff-4b1b-a1ed-cb68da001b09.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568786856448_5dff4383-b84f-4dbe-a035-7aa4a8f38b43.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568402220544_f40b572e-8a5c-42e2-856a-76ec66365fc8.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568412530432_d269a4a4-c631-4b49-840b-a8fe28d6a938.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568589462528_a89417cb-4826-4ac3-a78e-3795c6b1211e.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568996651264_d8b1f6bb-14fb-4ac7-b4d5-03aee074e0ad.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568468397824_9ab7d04a-455f-4e57-bdac-88d3ec5d18db.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568537221632_29694c12-cb9c-4f55-8437-3495a350fe7c.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568364000256_dbd6260e-614c-4730-b573-2de8dd742e38.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568381382912_9d2578c4-9dac-4bb1-9838-f3722f2ddfbe.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568392042752_77a66f47-5833-4806-a83c-a32e8b221a55.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568693170944_55337bd5-88a3-40dc-bebd-b6703ac53cbf.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568552717312_0f162e56-6cae-4fb6-a089-06ba722b7a28.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568901310720_76121603-895d-4385-b2bf-f6db1f4fff67.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568303472128_0f1d756c-eb7e-4cc8-833f-e4cfb1c7e061.pkl",
    "/mnt/ws-frb/projects/PHLAME/RSS_1_24/paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage/name=1737742568986957824_58bb9fd7-8d52-4d04-8144-0e69c405c673.pkl",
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
        "obs_mat_values": data.pset.obs_mat.T,
    }

    # ipdb.set_trace() # check obstacle dimension

    # fn_mat = f"kinova_scenario_from_aghf_soln_p={data.pset.p}_N={N}_kinova_no_obs_scene_1.mat"
    fn_mat = f"{data.pset.scenario_name}_from_aghf.mat"
    fp_mat = os.path.join(fp_folder, fn_mat)

    ipdb.set_trace()
    savemat(fp_mat, data_dict)












