# load and scenario and compute the final average control

from expe import analyze_scenario_result

fp_scenario = "../expe_kinova_no_obs/world_58_crocoddyl_run.mat" # it is actually a pickle!!
analyze_scenario_result(fp_scenario)