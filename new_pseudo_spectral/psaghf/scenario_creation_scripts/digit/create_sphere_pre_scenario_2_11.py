"""
Create pre-scenario 2-11. Consist of a single sphere with radius \in (0.1, 0.17].
A straight line was used as the initial trajectory and thus it has not been checked for obstacle collision.
That will be done in a matlab script(named /new_pseudo_spectral/matlab/digit/gen_obs_free_scenario/gen_scenario_2_11.m).

The .mat file must comprise of:
    obs_mat_values: (4, n_obstacles)
    q_traj: (200, N); N: number of bodies
    qd_start: (N, 1)
    qd_end: (N, 1)
"""

from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.aghf import Aghf

import numpy as np
import os
import ipdb
from scipy.io import savemat

FP_FOLDER_STORE = os.path.join( os.getcwd(), "../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" )

X0 = np.array([
    0.03358, -0.221485, 0.877359, 0.0115728, 0.448144, 0.017877, -0.337767, 0, 0, 0, 0, -0.342536, 0.0181872, -0.0867913, -0.0173879, 0.72856, -0.57865, 0.0453272, 0, 0, 0, 0,  # positions
    0.0288677, -1.23403, -0.4174, 5.22552, 3.57439, 0.00627865, 1.30725, 0, 0, 0, 0, -1.24942, 0.0234645, 1.25501, 1.6916, 2.18627, -2.62256, 0.0361543, 0, 0, 0, 0]).reshape(-1, 1, order='F') # vel

Xf = np.array([0.0453272, -0.57865, 0.72856, -0.0173877, -0.0867914, 0.0181872, -0.342536, 0, 0, 0, 0, -0.337767, 0.017877, 0.448144, 0.0115727, 0.877358, -0.221485, 0.03358, 0, 0, 0, 0, # positions
               0.0361534, -2.62255, 2.18627, 1.69161, 1.25502, 0.0234661, -1.24942, 0, 0, 0, 0, 1.30724, 0.00627199, 3.57403, 5.2248, -0.416963, -1.23411, 0.0288619, 0, 0, 0, 0]).reshape(-1, 1, order='F') # vel

obs_radius_list = [0.1073, 0.1145, 0.1218, 0.1291, 0.1364, 0.1436, 0.1509, 0.1582, 0.1655, 0.17]

p = 199
N = 22
run_name = "no_run"
s_max = 1.0
k = 10
abs_tol = 1e-4
rel_tol = 1e-4
method_name = "cvode"
max_steps = 1e8
ns_points = 50
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf" ) )
c_cons = 80
k_cons = 1_000_000_000
Q_TRAJ = None

mode = "general"
print_debug = False
use_jacobian = True

for ii, radius in enumerate(obs_radius_list):
    scenario_idx = ii + 2
    obs_mat_values = np.array([-0.18, -0.2, 0.0, radius]).reshape(1, -1)
    pset = ParameterSetActivatedSimpleSphere(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                            max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, c_cons=c_cons, k_cons=k_cons, obs_mat=obs_mat_values,
                                            scenario_idx=scenario_idx, q_traj=Q_TRAJ)
    Xi = pset.encode(pset.init_ps_values)
    q_traj = Xi[:, : N] # q_traj has time flipped
    q_traj = np.flip(q_traj, axis=0)

    qd_start = X0[ N : ]
    qd_end = Xf[ N :]
    obs_mat_values = obs_mat_values.reshape(4, -1)
    fp = os.path.join(FP_FOLDER_STORE, f"pre_scenario_{scenario_idx}.mat")
    data = {
        "obs_mat_values": obs_mat_values,
        "q_traj": q_traj,
        "qd_start": qd_start,
        "qd_end": qd_end,
    }

    savemat(fp, data)    
