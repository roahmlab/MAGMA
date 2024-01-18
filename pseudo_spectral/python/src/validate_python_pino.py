import ipdb
import scipy
import numpy as np
import numpy as np
from utils.cheb import cheb_diff
import matplotlib.pyplot as plt
import sympy as sp
from scikits.odes.odeint import odeint
from aghf.pde import rhs_pde
from aghf.sym_gen import NM_2p_cm
import ipdb
from scikits.odes import ode
import time
import ipdb
from sympy import symbols
from sympy import chebyshevt
from sympy import diff
from sympy import lambdify
from utils.extra import apply_func_to_vector
from sympy import Matrix
from aghf.pde import rhs_pde_pino
from utils.cheb import cheb_interp
import pinocchio as pin
# from aghf.sym_gen import NM_2p_cm, L_2p
from aghf.rhs_computation import update_dxds_pino, update_L

FP_DATA = "/home/cesarramos/repos/AGHF/pseudo_spectral/python/src/validating_code/L_NM_pino.mat"

matlab_data = scipy.io.loadmat(FP_DATA)
L_pino_mat = matlab_data['L_pino']
NM_mat = matlab_data['NM']
x = matlab_data['x']
xd = matlab_data['xd']
xdd = matlab_data['xdd']
k = matlab_data['k']

NB = xd.shape[0] // 2
Nt = int(xd.shape[1])
L_py_pino = np.zeros(Nt)
fp_dpend = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/dpend_v6.urdf"
model = pin.buildModelFromUrdf(fp_dpend)
NM_py_pino = np.zeros(shape=(Nt, 2*NB))

update_L(x.T, xd.T, k, NB, Nt, model, L_py_pino)
update_dxds_pino(model, Nt, NB, k, x.T, xd.T, xdd.T, NM_py_pino)

err_L = np.linalg.norm(L_py_pino - L_pino_mat.squeeze())
err_NM = np.linalg.norm(NM_mat - NM_py_pino.T)

print("error L: ", err_L)
print("err NM", err_NM)

# L_2p(x1, x2, x3, x4, xd1, xd2, xd3, xd4, k1)

ipdb.set_trace()