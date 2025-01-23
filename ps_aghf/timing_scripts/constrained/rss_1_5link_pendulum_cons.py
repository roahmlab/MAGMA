# Run each result 10 times and create mean solve times and variance
# Also manually compare the results with the one from the grid search

import pandas as pd
import os
import numpy as np

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../"))
rel_path_scenarios = "AGHF_comparisons/RSS_PHLAME2_scenarios"
folder_name = "pendulum_from_aghf_soln"
fp_folder_scenarios = os.path.join(base_dir, rel_path_scenarios, folder_name)


N_to_fp_pkl = {
    1: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737570142085899520_928328e0-d3bb-47a4-98f0-87b6d39fbc22.pkl",
    2: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737571441999440384_f6b9beb4-c1d8-4896-bb89-2401880a1e15.pkl",
    3: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737572137399113216_19a24adc-47c1-4a40-8859-5ff2d1b2e072.pkl",
    4: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737573102734080512_e175414e-d0d5-4f2c-af81-3af497480484.pkl",
    5: "/mnt/ws-frb/projects/PHLAME/RSS_exp1_1_22/paper_parallel_1_6_swingup_ph12_min_acc_v2/name=1737574055115816960_a0534ad5-5e92-436c-a606-707bc49bb965.pkl",
}

N_to_scenario_name = { 
 1: 'pendulum_scenario_from_aghf_soln_p=5_N=1.mat',
 2: 'pendulum_scenario_from_aghf_soln_p=7_N=2.mat',
 3: 'pendulum_scenario_from_aghf_soln_p=5_N=3.mat',
 4: 'pendulum_scenario_from_aghf_soln_p=5_N=4.mat',
 5: 'pendulum_scenario_from_aghf_soln_p=5_N=5.mat',
}

# Test for the 5 link pendulum, t_solve should be ~0.1s
data = pd.read_pickle(N_to_fp_pkl[5])
cons_flag = data.pset.cons_flag
param_dict = {
    'k_p': 100,
    'k_v': 100,
    'p': data.pset.p,
    's_max': data.pset.s_max,
    'k': data.pset.k,
    'scenario_name': N_to_scenario_name[5],
    'N': data.pset.N,
    # 'k_cons': 
}