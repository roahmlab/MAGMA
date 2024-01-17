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

fp_dpend = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/dpend_v6.urdf"
# load double pendulum
model = pin.buildModelFromUrdf(fp_dpend)
data = model.createData()
Nt = 1
NB = 2
k = 10
x = np.random.randn(2*NB, Nt)
xd = np.random.randn(2*NB, Nt)

x = np.array([
    0.0104994319560711,
    0.141616734678351,
    0.482809835482827,
    0.580618433453006,
    ])[:, np.newaxis]

xd = np.array([
    0.292988963991134,
    0.438866965577127,
    0.398265186954992,
    0.137305480611584,
    ])[:, np.newaxis]

xdd = np.array([
    0.952761708644887,
    0.360044666230198,
    0.836977407273554,
    0.0413357256847293,
])[:, np.newaxis]
       


# xdd = np.random.randn(2*NB, Nt)

zeros_ = np.zeros((NB, 1))



for ii in range(Nt):
    q = x[:NB, ii]#[:, np.newaxis]
    v = x[NB : 2 * NB, ii]#[:, np.newaxis]

    dx_p1 = xd[:NB, ii]#[:, np.newaxis]
    acc = xd[NB : 2 * NB, ii]#[:, np.newaxis]

    xddp1 = xdd[: NB, ii]
    xddp2 = xdd[NB : 2 * NB, ii]


    pin.computeABADerivatives(model, data, q, v, zeros_)
    dFD_dq = data.ddq_dq # dFD_dq
    dFD_dqd = data.ddq_dv # dFD_dqd
    dFD_dtau = data.Minv # dFD_dtau

    pin.nonLinearEffects(model, data, q, v) # this returns something
    C_bar = data.nle
    dCbar_dq, dCbar_dv,rnea_partial_da = pin.computeRNEADerivatives(model, data, q, v, zeros_)
    Cbar_dot = dCbar_dq@dx_p1 + dCbar_dv@acc

    # Get D and Ddot, while I implement it
    D = data.M
    D_dot = np.eye(NB)
    # Compute D_dot
    indicator = np.zeros(NB)
    zeros_v2 = np.zeros(NB)
    temp_g = model.gravity.linear.copy()
    model.gravity.linear = np.zeros(3)
    for jj in range(NB):
        indicator[jj] = 1.0
        q_val = q
        # rnea_partial_dq, ss1, ss2 = pin.computeRNEADerivatives(model, data, q, zeros_, indicator)
        rnea_partial_dq, ss1, ss2 = pin.computeRNEADerivatives(model, data, q, zeros_v2, indicator)
        # ipdb.set_trace()
        D_dot[:, jj] = rnea_partial_dq@dx_p1
        # v or dx_p1
        # am i doing exactly what bohao does?
        
        indicator[jj] = 0.0
    model.gravity.linear = temp_g

    N_p2p3p4_pino = np.zeros((NB,Nt))
    N_Ginv_d_dt_dL_dxd = np.zeros((NB,Nt))
    N = np.zeros((2*NB,Nt))
    M = np.zeros((2*NB,Nt))
    NM = np.zeros((2*NB,Nt))

    N_p2p3p4_pino_p1 = -dFD_dtau @ dFD_dtau @ dFD_dqd.T
    N_p2p3p4_pino_p2 = - 2 * D @ C_bar - 2 * D.T @ D @ acc
    N_p2p3p4_pino = N_p2p3p4_pino_p1 @ N_p2p3p4_pino_p2

    N_Ginv_d_dt_dL_dxd = 2*dFD_dtau @ dFD_dtau @ \
        (D_dot @ D @ acc + D_dot @ C_bar + \
        D.T @ D_dot @ acc + D.T @ D @ xddp2 + D.T @ Cbar_dot )
    
    N_p1 = 	2*( xddp1 - acc )
    N_p2 = N_Ginv_d_dt_dL_dxd + N_p2p3p4_pino

    M_p1 = k * np.zeros((NB,))
    M_p2 = k*2*dFD_dtau @ dFD_dtau @ (dx_p1 - v)

    N = np.concatenate((N_p1, N_p2), axis=0)
    M = np.concatenate((M_p1, M_p2), axis=0)
    NM = N + M

dx_ds = np.zeros(shape=(Nt, 2 * NB))

update_dxds_pino(model, Nt, NB, k, x, xd, xdd, dx_ds)
ipdb.set_trace()
# generate x
# generate xd
# generate xdd

# pybind11::dict get_NM(const Model& robot_model, const py::array_t<double>& xp1, 
#     const py::array_t<double>& xp2, const py::array_t<double>& xdp1, 
#     const py::array_t<double>& xdp2)