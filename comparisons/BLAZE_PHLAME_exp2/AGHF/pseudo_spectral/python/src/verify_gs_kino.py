import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import time
import ipdb
import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf_pybind
from datetime import datetime
from itertools import product
import pickle
import os
import concurrent.futures

folder_store = '/home/cesarch/repos/AGHF/pseudo_spectral/python/DONDOZO_STORAGE_gs_NM_kinova/'
fn = 't_solve:3.611114501953125-N:11-s_max:100-k:10000000000.0-abs_tol:1e-10-rel_tol:1e-10-method_name:cvode.pkl'
fp = os.path.join(folder_store, fn)

with open(fp, 'rb') as handle:
    res = pickle.load(handle)

ipdb.set_trace()
