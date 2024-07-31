
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.aghf import Aghf

import numpy as np
import os
import ipdb
from scipy.io import savemat

FP_FOLDER_STORE = os.path.join( os.getcwd(), "../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios" )

SCENARIO_NAME_TO_ICS = {
    "step": {
        "X0": np.array([
            0.03358, -0.221485, 0.877359, 0.0115728, 0.448144, 0.017877, -0.337767, 0, 0, 0, 0, -0.342536, 0.0181872, -0.0867913, -0.0173879, 0.72856, -0.57865, 0.0453272, 0, 0, 0, 0,  # positions
            0.0288677, -1.23403, -0.4174, 5.22552, 3.57439, 0.00627865, 1.30725, 0, 0, 0, 0, -1.24942, 0.0234645, 1.25501, 1.6916, 2.18627, -2.62256, 0.0361543, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
        "Xf": np.array([0.0453272, -0.57865, 0.72856, -0.0173877, -0.0867914, 0.0181872, -0.342536, 0, 0, 0, 0, -0.337767, 0.017877, 0.448144, 0.0115727, 0.877358, -0.221485, 0.03358, 0, 0, 0, 0, # positions
               0.0361534, -2.62255, 2.18627, 1.69161, 1.25502, 0.0234661, -1.24942, 0, 0, 0, 0, 1.30724, 0.00627199, 3.57403, 5.2248, -0.416963, -1.23411, 0.0288619, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
    },

    "kick": {
        "X0": np.array([0.10, 0, 0, 0, -0.20, 0, -0.30, 0, 0, 0, 0, -0.20, 0, -0.10, 0.080, 0.020, -0.10, -0.10, 0, 0, 0, 0, #position states
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
        "Xf": np.array([0, 0, 0, 0, 0, 0.3000, -0.4000, 0, 0, 0, 0, 0, 0, -0.7000, -3.0000, 1.5708, 0, 0, 0, 0, 0, 0, #position states
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
    },

    "wave": {
        "X0": np.array([0.1000, 0, 0, 0, -0.2000, 0, -0.3000, -1.5708, 0, 1.5708, 0, -0.2000, 0, -0.1000, 0.0800, 0.0200, -0.1000, -0.1000, 0, 0, 0, 0, #position states
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
        "Xf": np.array([0.1000, 0, 0, 0, -0.2000, 0, -0.3000, -1.5708, 0, 1.5708, 1.5708, -0.2000, 0, -0.1000, 0.0800, 0.0200, -0.1000, -0.1000, 0, 0, 0, 0, #position states
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
    },

    "stretch": {
        "X0": np.array([0.10, 0, 0, 0, -0.20, 0, -0.30, 0, 0, 0, 0, -0.20, 0, -0.10, 0.080, 0.020, -0.10, -0.10, 0, 0, 0, 0, #position states
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
        "Xf": np.array([0, -0.20, 0.80, -0.40, 1.1, 0.30, -0.40, 0, 0, 0, 0, 0, 0, -0.60, -0.40, 1, 0, 0, -0.30, 3.14100, 0, -0.70, #position states
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).reshape(-1, 1, order='F'),
    },
}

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
fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )
c_cons = 80
k_cons = 1_000_000_000
Q_TRAJ = None

mode = "general"
print_debug = False
use_jacobian = True
obs_mat_values = []
for scenario_name, ic in SCENARIO_NAME_TO_ICS.items():
    X0 = ic["X0"]
    Xf = ic["Xf"]
    pset = ParameterSetActivatedSimpleSphere(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                                                max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, c_cons=c_cons, k_cons=k_cons, obs_mat=obs_mat_values,
                                                scenario_idx=scenario_name, q_traj=Q_TRAJ)
    Xi = pset.encode(pset.init_ps_values)
    q_traj = Xi[:, : N] # q_traj has time flipped
    q_traj = np.flip(q_traj, axis=0)

    qd_start = X0[ N : ]
    qd_end = Xf[ N :]
    fp = os.path.join(FP_FOLDER_STORE, f"scenario_{scenario_name}.mat")
    data = {
        "q_traj": q_traj,
        "qd_start": qd_start,
        "qd_end": qd_end,
    }

    savemat(fp, data)