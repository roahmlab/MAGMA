import numpy as np
import math
import os
import ipdb
import matplotlib.pyplot as plt
import pandas as pd
from itertools import product
from scipy.io import loadmat
import multiprocessing as mp
from pebble import ProcessPool
from itertools import product

from croco_wrapper.run_urdf import gen_init_guess_from_q_traj

# This might be the wrong way to do this
import sys
sys.path.append("/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/")
from ps_aghf.utils import cleanup_folder

FP_URDF = os.path.abspath( os.path.join( os.getcwd(), "..", "..", "AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf" ) )
TIMEOUT = 60 * 5

MAX_WORKERS = 1 # because it seems like crocoddyl is not thread/multiprocess safe

print("MAX_WORKERS: ", MAX_WORKERS)

k_controller_vec = [0.0, 0.1, 1.0, 10.0]
weight_u_vec = [1e-4, 1e-3, 1e-2]
weight_x_vec = [1e-4, 0.0]
weight_xf_vec = [1.0]
dt_vec = [1e-2, 1e-3, 1e-4]

