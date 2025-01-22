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
folder_name = "pendulum_from_aghf_soln"
fp_folder = os.path.join(base_dir, rel_path_scenarios, folder_name)


N_to_fp_pkl = {
    1: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737570142085899520_928328e0-d3bb-47a4-98f0-87b6d39fbc22.pkl",
    2: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737571128700477696_456a9313-a44e-43ac-bd99-bd0e0d4dd679.pkl",
    3: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737572083961091584_ed142fac-cb70-4be5-a544-3b27cbcdaaae.pkl",
    4: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737573064608419328_4307c439-fab8-4277-9a4f-ab7c9eb6541e.pkl",
    5: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737574018602354688_c5d0de1f-dbdf-4e26-a5e2-fc77f9456c66.pkl",
    6: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737575011281355264_1c9edf88-bda3-4459-b814-80d4e7a28981.pkl",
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
    fn_mat = f"pendulum_scenario_from_aghf_soln_p={data.pset.p}_N={N}.mat"
    fp_mat = os.path.join(fp_folder, fn_mat)
    savemat(fp_mat, data_dict)




# Required fields: q_traj, qd_traj, qdd_traj, qd_start, qd_end, x_max, u_max, traj_times_vec
