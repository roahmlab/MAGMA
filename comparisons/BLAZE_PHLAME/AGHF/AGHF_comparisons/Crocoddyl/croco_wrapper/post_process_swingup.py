import numpy as np
from scipy.io import loadmat
from scipy.io import savemat
import time
import os
from run_urdf import run_croco
import math
import inspect
from run_urdf import make_dict_storage
from run_urdf import save_to_pickle
import ipdb

FOLDER_STORE = "/home/cesarch/repos/AGHF/AGHF_comparisons/Crocoddyl/expe_pendulum_swingup"

