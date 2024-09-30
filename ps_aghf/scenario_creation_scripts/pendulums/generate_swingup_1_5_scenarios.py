
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.aghf import Aghf

import numpy as np
import os
import ipdb
from scipy.io import savemat

FP_FOLDER_STORE = os.path.join( os.getcwd(), "../../AGHF_comparisons/pendulum_saved_worlds" )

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
c_cons = 80
k_cons = 1_000_000_000
Q_TRAJ = None

# j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
# fp_urdf = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )

mode = "general"
print_debug = False
use_jacobian = True
obs_mat_values = []

N_LINKS = [1, 2, 3, 4, 5]
for N in N_LINKS:
    scenario_name = f"pendulum_swingup_n_links={N}"
    X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
    X0[0] = -np.pi/2
    Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
    Xf[0] = np.pi/2
    j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
    fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
    # This is a hack to get a line initial 
    pset = ParameterSetBase(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name,
                            max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf)    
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