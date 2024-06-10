import os

from croco_wrapper.run_urdf import run_scenario_obstacles

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )

scenario_idx = 101

fp_scenario_mat = os.path.join(FOLDER_SCENARIOS, f"scenario_{scenario_idx}.mat")
weight_x = 1e-1
weight_u = 1e-1
weight_xf = 1e3
weight_obs = 1
weight_obs_fin = 1e3
robot_name = "kinova_gen3"
dt = 1e-2
t_total = 2.0
alpha_log = 1e-1

frame_names = [f"joint_{ii}" for ii in range(1, 8)] + ["end_effector"]