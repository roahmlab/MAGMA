# This should be reogranized soon

import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import time
import ipdb
import pinocchio as pin
import numpy as np
import matplotlib.pyplot as plt
from scikits.odes.odeint import odeint
import ipdb
import time
import ipdb
from aghf.pde import rhs_pde_pino, rhs_pde_pino_cpp
from utils.cheb import cheb_interp
from utils.cheb import get_chebnodes_Ds
from utils.cheb import get_q_func_q_mat
from aghf.pde import generate_line_ic
import cProfile
from pstats import SortKey, Stats
from scipy.integrate import solve_ivp
import aghf_pybind
from itertools import product

NB = 2
Nact = 2

x0 = np.array([-np.pi/2, 0.0, 0.0, 0.0], order='F', dtype=np.float64)[:, np.newaxis]
xf = np.array([np.pi/2, 0.0, 0.0, 0.0], order='F', dtype=np.float64)[:, np.newaxis]

s_max_values = []
