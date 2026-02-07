import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat
from itertools import product
import ipdb
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere
from ps_aghf.parameter_set import ParameterSetActivated
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets

base_dir = os.path.join(os.path.dirname(__file__), "../../../../")
FOLDER_SCENARIOS = os.path.join( base_dir, "AGHF_comparisons/RSS_PHLAME2_scenarios/kinova_constrained_obs/kinova_obs_p_7/")

base_storage = "/mnt/ws-frb/projects/PHLAME/RSS_1_24"

# N = 7
# Parameters common to all runs
PRINT_DEBUG = False
NS_POINTS = int(1e2)
RUN_NAME = "kinova-obstacles-p7"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e5)
# For forward simulation
DT = 1e-2
THS = [0.05, 0.1]
T_TOTAL = 2.0
K_P_VEC = [100]
K_V_VEC = [100]
K_CONTROLLER_LIST = list( product(K_P_VEC, K_V_VEC) )
METHOD_INT = "BDF"
# Real run
ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]
STOPPING_CRITERIA = "u_sq"
S_MAX_VEC = [10]
TIME_SCALING_FACTOR_VEC = [1.0]
K_VEC_1 = [1e4]
K_VEC_2 = [1e4]
P_VEC = [7]
TIMEOUT = 60 # time in seconds
MAX_WORKERS_SOLVE = 1
MAX_WORKERS_FWD = 40
C_CONS_VEC = [
    [100, 100, 100, None, None],
]
K_CONS_VEC = [
    [1e7, 1e6, 1e6, None, None, None],
]
# S_MAX_VEC = [10]
# TIME_SCALING_FACTOR_VEC = [1.0]
# K_VEC_1 = [1e4]
# K_VEC_2 = [1e4]
# P_VEC = [5]
# TIMEOUT = 60 # time in seconds
# MAX_WORKERS_SOLVE = mp.cpu_count()
# MAX_WORKERS_FWD = mp.cpu_count()
# C_CONS_VEC = [
#     [100, 100, 100, None, None],
# ]
# K_CONS_VEC = [
#     [1e7, 1e6, 1e6, None, None, None]
# ]
# N_links = [1, 2, 3, 4,  5]

# indices = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
# index_to_scenario_name_easy = {ii: f"scenario_e_{ii}_p7" for ii in range(1, 11)}
# index_to_scenario_name_hard = {ii: f"scenario_h_{ii}_p7" for ii in range(1, 11)}

scenario_names = ['scenario_e_2_p7']

# N_to_fp_urdf = {ii: os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(ii)}.urdf") \
#                 for ii in range(1, 6)}
# N_to_fp_urdf = {ii: os.path.abspath( os.path.join( base_dir, f"ps_aghf/tuning_scripts/pendulums/constrained/../../../../ps_aghf/urdfs/pendulums/pen-{int(ii)}.urdf" ) ) \
#                 for ii in range(1, 6)}
# N_to_j_type = {ii: (2 * np.ones(shape=(ii, 1))).astype(dtype=np.double, order='F') for ii in range(1, 6)}
fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
j_type = (3 * np.ones(shape=(7, 1))).astype(dtype=np.double, order='F')

########################################################################
FN_FOLDER = "paper_parallel_kinova_ph12_p7_all_timescaling=1_percentage"
########################################################################

# FP_FOLDER_STORE = os.path.join(base_dir, "ps_aghf/storage/", FN_FOLDER)
FP_FOLDER_STORE = os.path.join(base_storage, FN_FOLDER)

FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
# FP_FOLDER_OUTPUT = os.path.join(base_dir, "ps_aghf/storage/", FN_FOLDER_OUTPUT)
FP_FOLDER_OUTPUT = os.path.join(base_storage, FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"
FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
# for post processing
# FP_FOLDER_INPUT = os.path.join(base_dir, "ps_aghf/storage/", FN_FOLDER)
FP_FOLDER_INPUT = os.path.join(base_storage, FN_FOLDER)

FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
FP_FOLDER_PICKLES = FP_FOLDER_INPUT

def main():
    cleanup_folder(FP_FOLDER_STORE)
    all_psets_ph1 = []
    all_psets_ph2 = []
    
    # for index in indices:
    #     scenario_name = index_to_scenario_name_easy[index]
    #     fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
    #     # fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
    #     # j_type = N_to_j_type[N]
    #     data_scenario = loadmat(fp_scenario)
    #     q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    #     q_start = q_traj[0, :].reshape(7, 1)
    #     q_end = q_traj[-1, :].reshape(7, 1)
    #     qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(7, 1)
    #     qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(7, 1)
    #     obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').reshape(-1)
    #     x_max = data_scenario['x_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     u_max = data_scenario['u_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     x_min = data_scenario['x_min'].astype(dtype=np.double, order='F').reshape(-1)
    #     u_min = data_scenario['u_min'].astype(dtype=np.double, order='F').reshape(-1)
        
    #     x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    #     xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
    #     # breakpoint()
        
        
    #     curr_psets_ph1 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC_1, abs_tol_v=ABS_TOL_VEC, 
    #                                          rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
    #                                          max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
    #                                          N=7, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
    #                                          x_max_lower= x_min,
    #                                          x_max_upper= x_max, 
    #                                          u_max_lower= u_min, 
    #                                          u_max_upper= u_max,
    #                                          c_cons_v=C_CONS_VEC, 
    #                                          k_cons_v=K_CONS_VEC, 
    #                                          obs_mat=obs_mat,
    #                                          class_cons=ParameterSetActivated,
    #                                          time_scaling_factor_v=TIME_SCALING_FACTOR_VEC)
        
    #     curr_psets_ph2 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC_1, abs_tol_v=ABS_TOL_VEC, 
    #                                          rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
    #                                          max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
    #                                          N=7, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
    #                                          x_max_lower= x_min,
    #                                          x_max_upper= x_max, 
    #                                          u_max_lower= u_min, 
    #                                          u_max_upper= u_max,
    #                                          c_cons_v=C_CONS_VEC, 
    #                                          k_cons_v=K_CONS_VEC, 
    #                                          obs_mat=obs_mat,
    #                                          class_cons=ParameterSetActivated,
    #                                          time_scaling_factor_v=TIME_SCALING_FACTOR_VEC)
    #     all_psets_ph1 += curr_psets_ph1
    #     all_psets_ph2 += curr_psets_ph2
    
    # for index in indices:
    #     scenario_name = index_to_scenario_name_hard[index]
    #     fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
    #     # fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
    #     # j_type = N_to_j_type[N]
    #     data_scenario = loadmat(fp_scenario)
    #     q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
    #     q_start = q_traj[0, :].reshape(7, 1)
    #     q_end = q_traj[-1, :].reshape(7, 1)
    #     qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(7, 1)
    #     qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(7, 1)
    #     obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').reshape(-1)
    #     x_max = data_scenario['x_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     u_max = data_scenario['u_max'].astype(dtype=np.double, order='F').reshape(-1)
    #     x_min = data_scenario['x_min'].astype(dtype=np.double, order='F').reshape(-1)
    #     u_min = data_scenario['u_min'].astype(dtype=np.double, order='F').reshape(-1)
        
    #     x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
    #     xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
        
    #     curr_psets_ph1 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC_1, abs_tol_v=ABS_TOL_VEC, 
    #                                          rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
    #                                          max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
    #                                          N=7, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
    #                                          x_max_lower= x_min,
    #                                          x_max_upper= x_max, 
    #                                          u_max_lower= u_min, 
    #                                          u_max_upper= u_max,
    #                                          c_cons_v=C_CONS_VEC, 
    #                                          k_cons_v=K_CONS_VEC, 
    #                                          obs_mat=obs_mat,
    #                                          class_cons=ParameterSetActivated,
    #                                          time_scaling_factor_v=TIME_SCALING_FACTOR_VEC)
        
    #     curr_psets_ph2 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC_1, abs_tol_v=ABS_TOL_VEC, 
    #                                          rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
    #                                          max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
    #                                          N=7, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
    #                                          x_max_lower= x_min,
    #                                          x_max_upper= x_max, 
    #                                          u_max_lower= u_min, 
    #                                          u_max_upper= u_max,
    #                                          c_cons_v=C_CONS_VEC, 
    #                                          k_cons_v=K_CONS_VEC, 
    #                                          obs_mat=obs_mat,
    #                                          class_cons=ParameterSetActivated,
    #                                          time_scaling_factor_v=TIME_SCALING_FACTOR_VEC)
    #     # ipdb.set_trace()
    #     all_psets_ph1 += curr_psets_ph1
    #     all_psets_ph2 += curr_psets_ph2
    
    for scenario_name in scenario_names:
        fp_scenario = os.path.join(FOLDER_SCENARIOS, scenario_name + ".mat")
        # fp_urdf = os.path.join(base_dir, "AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf")
        # j_type = N_to_j_type[N]
        data_scenario = loadmat(fp_scenario)
        q_traj = data_scenario['q_traj'].astype(dtype=np.double, order='F')
        q_start = q_traj[0, :].reshape(7, 1)
        q_end = q_traj[-1, :].reshape(7, 1)
        qd_start = data_scenario['qd_start'].astype(dtype=np.double, order='F').reshape(7, 1)
        qd_end = data_scenario['qd_end'].astype(dtype=np.double, order='F').reshape(7, 1)
        
        # obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').reshape(-1) # bug
        obs_mat = data_scenario['obs_mat_values'].astype(dtype=np.double, order='F').T

        # ipdb.set_trace()
        x_max = data_scenario['x_max'].astype(dtype=np.double, order='F').reshape(-1)
        u_max = data_scenario['u_max'].astype(dtype=np.double, order='F').reshape(-1)
        x_min = data_scenario['x_min'].astype(dtype=np.double, order='F').reshape(-1)
        u_min = data_scenario['u_min'].astype(dtype=np.double, order='F').reshape(-1)
        
        x0 = np.concatenate( ( q_start, qd_start ) ).astype(dtype=np.double, order='F')
        xf = np.concatenate( ( q_end, qd_end ) ).astype(dtype=np.double, order='F')
        
        curr_psets_ph1 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC_1, abs_tol_v=ABS_TOL_VEC, 
                                             rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
                                             max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
                                             N=7, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
                                             x_max_lower= x_min,
                                             x_max_upper= x_max, 
                                             u_max_lower= u_min, 
                                             u_max_upper= u_max,
                                             c_cons_v=C_CONS_VEC, 
                                             k_cons_v=K_CONS_VEC, 
                                             obs_mat=obs_mat,
                                             class_cons=ParameterSetActivated,
                                             time_scaling_factor_v=TIME_SCALING_FACTOR_VEC)
        
        curr_psets_ph2 = generate_parameter_sets(p_v=P_VEC, s_max_v=S_MAX_VEC, k_v=K_VEC_2, abs_tol_v=ABS_TOL_VEC, 
                                             rel_tol_v=REL_TOL_VEC, run_name=RUN_NAME, method_name=METHOD_NAME,
                                             max_steps=MAX_STEPS, ns_points=NS_POINTS, scenario_name=scenario_name, 
                                             N=7, j_type=j_type, fp_urdf=fp_urdf, X0=x0, Xf=xf, q_traj=q_traj,
                                             x_max_lower= x_min,
                                             x_max_upper= x_max, 
                                             u_max_lower= u_min, 
                                             u_max_upper= u_max,
                                             c_cons_v=C_CONS_VEC, 
                                             k_cons_v=K_CONS_VEC, 
                                             obs_mat=obs_mat,
                                             class_cons=ParameterSetActivated,
                                             time_scaling_factor_v=TIME_SCALING_FACTOR_VEC)
        # ipdb.set_trace()
        all_psets_ph1 += curr_psets_ph1
        all_psets_ph2 += curr_psets_ph2
        # ipdb.set_trace()
    print("number of cases for phase1: ", len(all_psets_ph1))
    print("number of cases for phase2: ", len(all_psets_ph2))

    # ipdb.set_trace()
    experiment = Experiment(parameter_sets_ph1=all_psets_ph1, 
                            parameter_sets_ph2=all_psets_ph2, 
                            timeout=TIMEOUT, 
                            print_debug=PRINT_DEBUG, 
                            folder_store=FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=int(MAX_WORKERS_SOLVE), debug=False, skip_ph1=False, force_ph2=True)
    
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS_FWD)
    print("finished postprocessing")
    
    N_to_fp_urdf = {ii: fp_urdf for ii in range(1, 10)}
    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE, fp_folder_scenarios=FOLDER_SCENARIOS, method_int=METHOD_INT)
    pp_fwd.run(MAX_WORKERS_FWD, debug=False)
    print("finished forward simulating")

if __name__ == "__main__":
    main()