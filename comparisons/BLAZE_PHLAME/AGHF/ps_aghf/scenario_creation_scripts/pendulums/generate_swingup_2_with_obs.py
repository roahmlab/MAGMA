from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.aghf import Aghf

import numpy as np
import os
from scipy.io import savemat

FP_FOLDER_STORE = os.path.join(os.getcwd(), "../../AGHF_comparisons/pendulum_saved_worlds/pearllin")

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

OBS_MAT = np.array([0.0, 0.0, -0.5, 0.5]).reshape(1, -1)

print_debug = False
use_jacobian = True

scenario_name = "scenario_3_with_obs"
X0 = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
X0[0] = -np.pi * 0.5
Xf = np.zeros(shape=(2*N, 1), dtype=np.double, order='F')
Xf[0] = np.pi * 0.5
j_type = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
fp_urdf = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")

pset = ParameterSetActivatedSimpleSphere(p=p, N=N, X0=X0, Xf=Xf, name=run_name, s_max=s_max, k=k, abs_tol=abs_tol, rel_tol=rel_tol, method_name=method_name, scenario_name=scenario_name,
                                         max_steps=max_steps, ns_points=ns_points, j_type=j_type, fp_urdf=fp_urdf, c_cons=c_cons, k_cons=k_cons, obs_mat=OBS_MAT, q_traj=Q_TRAJ)

Xi = pset.encode(pset.init_ps_values)
q_traj = Xi[:, : N] # q_traj has time flipped
q_traj = np.flip(q_traj, axis=0)

l1 = 0.5
l2 = 0.5

# perturb trajectory if it collides with obstacle

for i in range(0, q_traj.shape[0]):

    # forward kinematics
    theta_1 = q_traj[i, 0]
    theta_2 = q_traj[i, 1]

    x1 = l1 * np.sin(theta_1)
    z1 = -l1 * np.cos(theta_1)
    x2 = x1 + l2 * np.sin(theta_1 + theta_2)
    z2 = z1 - l2 * np.cos(theta_1 + theta_2)

    while (np.sqrt((x1 - 0.0)**2 + (z1 - -0.5)**2) < 0.5):
        # perturb and update
        theta_1 = theta_1 + (np.pi / 4.0)
        x1 = l1 * np.sin(theta_1)
        z1 = -l1 * np.cos(theta_1)
        x2 = x1 + l2 * np.sin(theta_1 + theta_2)
        z2 = z1 - l2 * np.cos(theta_1 + theta_2)
    
    while (np.sqrt((x2 - 0.0)**2 + (z2 - -0.5)**2) < 0.5):
        # perturb and update
        theta_2 = theta_2 + (np.pi / 4.0)
        x2 = x1 + l2 * np.sin(theta_1 + theta_2)
        z2 = z1 - l2 * np.cos(theta_1 + theta_2)

    q_traj[i, 0] = theta_1
    q_traj[i, 1] = theta_2

qd_start = X0[ N : ]
qd_end = Xf[ N :]
obs_mat_values = OBS_MAT.reshape(4, -1)

fp = os.path.join(FP_FOLDER_STORE, f"{scenario_name}.mat")
data = {
    "obs_mat_values": obs_mat_values,
    "q_traj": q_traj,
    "qd_start": qd_start,
    "qd_end": qd_end,
}

savemat(fp, data)