# Run 100 scenarios on the kinova arm using crocoddyl

from run_urdf import run_all_scenarios


FOLDER_SCENARIOS = "/home/cesarch/repos/AGHF/AGHF_comparisons/kinova_saved_random_worlds"
FOLDER_STORE = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/expe_kinova_no_obs"

n_runs_per_scenario = 10
weight_x = 1e-2
weight_u = 1e-3
weight_xf = 1e3
robot_name = "kinova_gen3"
t_final = 2
dt = 1e-4
run_all_scenarios(FOLDER_SCENARIOS, weight_x, weight_u, weight_xf, robot_name, n_runs_per_scenario, dt, t_final, FOLDER_STORE)