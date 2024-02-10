import os
import pickle
import concurrent.futures
import pandas as pd
import ipdb
from aghf.pde import rhs_pde_pino_cpp
import aghf.aghf_pybind as aghf_pybind
from utils.cheb import get_q_func_q_mat
import pinocchio as pin
from utils.cheb import get_chebnodes_Ds
import numpy as np
import scipy.integrate as integrate
from aghf.pde import integrand_act_pino
from tqdm import tqdm

class PostProcess:
    def __init__(self, fp_folder):
        self.fp_folder = fp_folder

    def list_files(self, folder_path):
        files = [f for f in os.listdir(self.fp_folder) if os.path.isfile(os.path.join(self.fp_folder, f))]
        return files

    