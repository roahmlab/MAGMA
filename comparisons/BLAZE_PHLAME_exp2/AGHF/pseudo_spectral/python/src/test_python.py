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
import os
import pinocchio as pin
import aghf_interface
from aghf.rhs_computation import update_dxds_pino
from aghf.rhs_computation import update_L
from aghf.sym_gen import L_2p

fp_dpend = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/dpend_v6.urdf"
# load double pendulum
model = pin.buildModelFromUrdf(fp_dpend)
data = model.createData()
Nt = 1
NB = 2
k = 10
# x = np.random.randn(2*NB, Nt)
# xd = np.random.randn(2*NB, Nt)

x = np.array([
    0.0104994319560711,
    0.141616734678351,
    0.482809835482827,
    0.580618433453006,
    ])[:, np.newaxis].T

xd = np.array([
    0.292988963991134,
    0.438866965577127,
    0.398265186954992,
    0.137305480611584,
    ])[:, np.newaxis].T

xdd = np.array([
    0.952761708644887,
    0.360044666230198,
    0.836977407273554,
    0.0413357256847293,
])[:, np.newaxis].T

# def update_L(x, xd, k, NB, Nt, model, L_store):
#     """
#     Update input:
#     ------------
#     L_store: (Nt,)
#     """
#     tau = np.zeros(NB)
#     xd_minus_Fd = np.zeros(2 * NB)
#     k_diag = np.eye(NB) * k
#     G = np.eye(2 * NB)
#     data = model.createData() # maybe this call is expensive and can be called only once
#     G[ : NB, : NB ] = k_diag

#     for ii in range(Nt):
#         xp1 = x[ ii, : NB]
#         xp2 = x[ii, NB : 2 * NB]
#         xdp1 = xd[ii, : NB]
#         xdp2 = xd[ii, NB : 2 * NB]        
        
#         ddq = pin.aba(model, data,  xp1, xp2, tau)
#         xd_minus_Fd[: NB] = xdp1 - xp2
#         xd_minus_Fd[NB : 2 * NB] = xdp2 - ddq
#         L_store[ii] = xd_minus_Fd.T @ G @ xd_minus_Fd

L_store = np.zeros(Nt)
update_L(x, xd, k, NB, Nt, model, L_store)
x = x.squeeze()
xd = xd.squeeze()
l_sym = L_2p(x[0], x[1], x[2], x[3], xd[0], xd[1], xd[2], xd[3], k)

ipdb.set_trace()