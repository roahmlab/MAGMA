# import os
# import numpy as np
# import ipdb
# from ps_aghf.parameter_set import ParameterSetBase
# from ps_aghf.experiment import Experiment
# from ps_aghf.utils import cleanup_folder
# from ps_aghf.post_processing import PostProcessing

# FP_DATA = os.path.join(os.getcwd(), "storage/", "soft_swinup_data", "soft_swingup_data.npz")
# data = np.load(FP_DATA)
# X0_mat = data['X0_mat']
# Xf_mat = data['Xf_mat']
# n_samples = X0_mat.shape[1]

# N = 5
# ABS_TOL = 1e-4
# REL_TOL = 1e-4
# METHOD_NAME = "cvode"
# MAX_STEPS = int(1e8)
# NS_POINTS = int(1e2)
# J_TYPE = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')
# FP_URDF = os.path.join(os.getcwd(), f"../../AGHF_comparisons/urdfs/pendulums/pen-{int(N)}.urdf")
# IC_TYPE = None
# TIMEOUT = 60 * 30 # time in seconds
# SET_OBSTACLES = False
# PRINT_DEBUG = False
# FP_FOLDER_PICKLES = os.path.join(os.getcwd(), "storage/", "soft_swing_experiment")
# FP_FOLDER_CSV = os.path.join(os.getcwd(), "storage/", "soft_swing_experiment_csv")
# MAX_WORKERS = 24
# s_max_values = [0.4, 0.3, 0.15, 0.8]
# k_values = [5000, 4000, 1000, 5000]
# p_values = [25, 18, 19, 40]
# FN_TABLE = "result_soft_swingup_low_acc.csv"
# FN_ALL = "result_soft_swingup_low_acc_all.csv"
# ipdb.set_trace()
# all_psets = []
# for ii in range(n_samples):
#     for s_max, k, p in zip(s_max_values, k_values, p_values):
#         # ipdb.set_trace()
#         pset = ParameterSetBase(
#             p=p, 
#             N=N, 
#             X0=X0_mat[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F'),
#             Xf=Xf_mat[:, ii].reshape(-1, 1).astype(dtype=np.double, order='F'), 
#             name=f"pend_{ii}_smax_{s_max}_k_{k}_p_{p}", 
#             s_max=s_max, 
#             k=k, 
#             abs_tol=ABS_TOL, 
#             rel_tol=REL_TOL, 
#             method_name=METHOD_NAME, 
#             max_steps=MAX_STEPS, 
#             ns_points=NS_POINTS, 
#             j_type=J_TYPE,
#             fp_urdf=FP_URDF,
#             IC_type=IC_TYPE)
#         all_psets.append(pset)

# print("number of cases: ", len(all_psets))
# cleanup_folder(FP_FOLDER_PICKLES)
# cleanup_folder(FP_FOLDER_CSV)

# # import ipdb; ipdb.set_trace()
# experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_PICKLES)
# experiment.run_parallel(max_workers=MAX_WORKERS)

# # TO POST PROCESSING
# pp = PostProcessing(FP_FOLDER_PICKLES, FP_FOLDER_CSV, dt=1e-2)
# _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)


# # ipdb.set_trace()