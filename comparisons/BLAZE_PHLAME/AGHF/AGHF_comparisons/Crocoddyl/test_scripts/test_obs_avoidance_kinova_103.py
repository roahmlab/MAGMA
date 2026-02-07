import os
import ipdb
import numpy as np
from scipy.io import loadmat
from scipy.io import savemat

from croco_wrapper.run_urdf import run_scenario_obstacles

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )

scenario_idx = 103

fp_mat = os.path.join(FOLDER_SCENARIOS, f"scenario_{scenario_idx}.mat")
weight_x = 1e2
weight_u = 1.0
weight_xf = 0.0
weight_obs = 1.0
weight_obs_fin = weight_obs

robot_name = "kinova_gen3"
dt = 1e-2
t_total = 2.0
alpha_log = 1e-2

frame_names = [f"joint_{ii}" for ii in range(1, 8)]

X, U, t_solve = run_scenario_obstacles(fp_mat, weight_x, weight_u, weight_xf, weight_obs, weight_obs_fin, robot_name, dt, t_total, alpha_log, frame_names)

print("U norm: ", np.linalg.norm(U))
print("t solve: ", t_solve)

loaded_data = loadmat(fp_mat)

data = {
    "q_traj_ini": X[:, 0:7],
    "q_traj_fin": X[:, 0:7],
    "obs_mat": loaded_data["obs_mat_values"],
    "fp_urdf": '/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf',
}
# ipdb.set_trace()

savemat(os.path.join("test_scripts", "temp_storage", "data_croco_spheres.mat"), data)

# storage result in .mat that can be processed by the matlab script