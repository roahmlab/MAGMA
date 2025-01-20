from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.aghf import Aghf

import numpy as np
import os
import ipdb
from scipy.io import savemat

# Get base directory path
base_dir = os.path.join(os.path.dirname(__file__), "../..")

FP_FOLDER_STORE = os.path.abspath(os.path.join(base_dir, "../AGHF_comparisons/RSS_PHLAME2_scenarios" ))

p = 199
N = 2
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

# # Setup state limits
X_max = np.array([1000,1000,1000,1000,1000,1000, 5,5,5,5,5,5], dtype=np.double, order='F')

# Setup input limits
U_max = np.array([400, 300, 200, 150, 100, 50], dtype=np.double, order='F')

# # Setup state limits
# X_max = np.array([50,50,50,50,50,50, 10,50,50,50,50,50], dtype=np.double, order='F')

# # Setup input limits
# U_max = np.array([1000, 1000, 1000, 1000, 1000, 1000], dtype=np.double, order='F')


N_LINKS = [1, 2, 3, 4, 5, 6]
# N_LINKS = [1, 2, 3, 4, 5]

n_links_len = len(N_LINKS)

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
    
    x_max = X_max[:N]
    x_max = np.append(x_max,X_max[n_links_len:N+n_links_len])
    u_max = U_max[-N:]
    
    # import pdb; pdb.set_trace()
    
    fp = os.path.join(FP_FOLDER_STORE, f"scenario_{scenario_name}.mat")
    data = {
        "q_traj": q_traj,
        "qd_start": qd_start,
        "qd_end": qd_end,
        "x_max": x_max,
        "u_max": u_max,
    }

    # import pdb; pdb.set_trace()
    savemat(fp, data)    