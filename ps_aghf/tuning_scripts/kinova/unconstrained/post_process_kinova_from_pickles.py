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

# Folders to store results, they will be created if they don't exist. If they do, the files inside of it will be deleted.
FN_FOLDER = "aug_kinova_unconstrained_worlds_gs"
FP_FOLDER_STORE = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FP_FOLDER_INPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER)
FN_FOLDER_OUTPUT = FN_FOLDER + "_csv"
FP_FOLDER_OUTPUT = os.path.join(os.getcwd(), "storage/", FN_FOLDER_OUTPUT)
FN_TABLE = "result_" + FN_FOLDER + ".csv"
FN_ALL = "result_" + FN_FOLDER + "_all.csv"

MAX_WORKERS = mp.cpu_count()
N = 7 # number of bodies
J_TYPE = (3 * np.ones(shape=(N, 1))).astype(dtype=np.double, order='F')

# For forward simulation
DT = 1e-2
TRAIL_INDICES = [80, 27, 90, 40, 92, 15, 1, 54, 19, 91, 49, 45] # worlds 49, 45 are the easy worlds

FOLDER_SCENARIOS = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/kinova_saved_random_worlds" ) )

FP_URDF = "/home/cesarch/repos/AGHF/AGHF_comparisons/urdfs/kinova.urdf"
FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/kinova.urdf" ) )

def main():
    # TO POST PROCESS
    pp = PostProcessing(FP_FOLDER_INPUT, FP_FOLDER_OUTPUT, dt=DT)
    _ = pp.run(FN_TABLE, FN_ALL, MAX_WORKERS)

if __name__ == "__main__":
    main()