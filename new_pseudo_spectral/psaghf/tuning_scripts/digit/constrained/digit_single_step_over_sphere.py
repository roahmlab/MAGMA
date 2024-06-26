import ipdb
import numpy as np
import multiprocessing as mp
import os
import os
from scipy.io import loadmat

from ps_aghf.aghf import PostAghf
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetBase
from ps_aghf.experiment import Experiment
from ps_aghf.utils import cleanup_folder
from ps_aghf.post_processing import PostProcessing
from ps_aghf.post_processing import PostProcessingFwdSuccess
from ps_aghf.parameter_set import generate_parameter_sets
from ps_aghf.parameter_set import ParameterSetActivatedSimpleSphere

ABS_TOL_VEC = [1e-4]
REL_TOL_VEC = [1e-4]

# Parameters for the test grid search
S_MAX_VEC = [50]
K_VEC = [1e2, 5e2, 1e3, 5e3, 1e4, 5e4, 1e5, 5e5, 1e6, 5e6, 1e7, 5e7, 1e8, 5e8, 1e9]
P_VEC = [5, 7, 10, 15, 16, 17, 18, 19, 20, 25,  30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 150, 200]
TIMEOUT = 60 * 30 # time in seconds
C_CONS_VEC = [50,  200]
K_CONS_VEC = [1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9]

# NOTE
# Parameters for test run
# S_MAX_VEC = [1e-3]
# K_VEC = [ 1e4, 5e4]
# P_VEC = [5,]
# TIMEOUT = 60 * 0.1 # time in seconds
# C_CONS_VEC = [50]
# K_CONS_VEC = [1e2, ]


FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf" ) )

X0 = np.array([
    0.03358, -0.221485, 0.877359, 0.0115728, 0.448144, 0.017877, -0.337767, 0, 0, 0, 0, -0.342536, 0.0181872, -0.0867913, -0.0173879, 0.72856, -0.57865, 0.0453272, 0, 0, 0, 0,  # positions
    0.0288677, -1.23403, -0.4174, 5.22552, 3.57439, 0.00627865, 1.30725, 0, 0, 0, 0, -1.24942, 0.0234645, 1.25501, 1.6916, 2.18627, -2.62256, 0.0361543, 0, 0, 0, 0]).reshape(-1, 1, order='F') # vel

Xf = np.array([0.0453272, -0.57865, 0.72856, -0.0173877, -0.0867914, 0.0181872, -0.342536, 0, 0, 0, 0, -0.337767, 0.017877, 0.448144, 0.0115727, 0.877358, -0.221485, 0.03358, 0, 0, 0, 0, # positions
               0.0361534, -2.62255, 2.18627, 1.69161, 1.25502, 0.0234661, -1.24942, 0, 0, 0, 0, 1.30724, 0.00627199, 3.57403, 5.2248, -0.416963, -1.23411, 0.0288619, 0, 0, 0, 0]).reshape(-1, 1, order='F') # vel

#####################
FN_FOLDER = "digit_step_over_obstacle_tune"
#####################

FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"
FN_FWD = "result_" + FN_FOLDER + "_fwd_success.csv"
# for post processing
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)

# Parameters common to all runs
SET_OBSTACLES = True # this will be deprecated soon
PRINT_DEBUG = False
NS_POINTS = int(50)
RUN_NAME = "grid-search-over-obstacle-digit-tune"
METHOD_NAME = "cvode"
MAX_STEPS = int(1e8)
MAX_WORKERS = mp.cpu_count() - 5 # for my laptop
# MAX_WORKERS = 150 # for particles


N = 22 # number of bodies
J_TYPE = (2 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

# For forward simulation
DT = 1e-2
THS = [0.05, 0.1, 0.15, 0.20]
T_TOTAL = 2.0
K_CONTROLLER_LIST = [0, 0.1, 1, 10]
FP_TABLE_CSV = os.path.join(FP_FOLDER_OUTPUT, FN_TABLE)
FP_TABLE_OUTPUT = os.path.join(FP_FOLDER_OUTPUT, FN_FWD)
FP_FOLDER_FWD_STORE = FP_FOLDER_STORE
N_to_fp_urdf = {22: FP_URDF}
FP_FOLDER_PICKLES = FP_FOLDER_INPUT
STOPPING_CRITERIA = "acc_diff"

# obstacles
OBS_MAT = np.array([-0.23, -0.23, 0.2, 0.05]).reshape(1, -1)
Q_TRAJ = None
SCENARIO_IDX = None


def main():
    cleanup_folder(FP_FOLDER_STORE)

    all_psets = generate_parameter_sets(P_VEC, S_MAX_VEC, K_VEC, ABS_TOL_VEC, REL_TOL_VEC, RUN_NAME,
                                        METHOD_NAME, MAX_STEPS, NS_POINTS, N, J_TYPE, FP_URDF,
                                        X0, Xf, class_cons=ParameterSetActivatedSimpleSphere, c_cons_v=C_CONS_VEC,
                                        k_cons_v=K_CONS_VEC, obs_mat=OBS_MAT, scenario_idx=SCENARIO_IDX, q_traj=Q_TRAJ)
    

    print("number of cases: ", len(all_psets))
    experiment = Experiment(all_psets, TIMEOUT, PRINT_DEBUG, SET_OBSTACLES, FP_FOLDER_STORE)
    experiment.run_parallel(max_workers=MAX_WORKERS)

    # TO POST PROCESS part 1
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT, stopping_criteria=STOPPING_CRITERIA)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)
    print("finished postprocessing")

    pp_fwd = PostProcessingFwdSuccess(FP_TABLE_CSV, FP_TABLE_OUTPUT, DT, THS, FP_FOLDER_PICKLES, T_TOTAL, K_CONTROLLER_LIST, N_to_fp_urdf, update_scenario_idx=False,
                                    fp_folder_fwd_store=FP_FOLDER_FWD_STORE)
    pp_fwd.run(MAX_WORKERS)
    print("finished forward simulating")    

if __name__ == "__main__":
    main()