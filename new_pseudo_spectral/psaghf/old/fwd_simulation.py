import numpy as np
import pinocchio as pin
from scipy.interpolate import interp1d
import ipdb

"""
ONE OF THIS FUNCTION IS WRONG.
THE CONTROL EXTRACTION DOESN'T MATCH WITH MATLAB.
"""

def get_Fbar_inv_Fd(xp1, xp2, xdp1, xdp2, model):
    Fbar_inv = np.eye(2*model.nv)
    tau = np.zeros(model.nv)
    Fd = np.zeros( 2 * model.nv )
    data = model.createData()
    D = np.eye(model.nv)

    # Compute drift
    ddq = pin.aba(model, data,  xp1, xp2, tau)
    Fd[ : model.nv] = xp2
    Fd[ model.nv : 2 * model.nv ] = ddq

    # Compute the mass matrix
    pin.crba(model, data, xp1)
    D[:, :] = data.M

    Fbar_inv[ : model.nv, : model.nv] = D


    return Fbar_inv, Fd

def get_qdd(xp1, xp2, model):
    data = model.createData()
    tau = np.zeros(model.nv)
    ddq = pin.aba(model, data,  xp1, xp2, tau)
    return ddq

def ode_fwd_integrate(t, x, U_sol, time_u, model):
    NB = model.nv
    q = x[ : NB]
    qd = x[NB : ]
    U_interp = interp1d(time_u, U_sol, kind='linear', fill_value='extrapolate')(t)
    u_curr = U_interp.reshape(-1)

    qdd = get_qdd(q, qd, model)

    dxdt = np.concatenate( (qd, qdd ) ) # this might be super slow
    return dxdt

def extract_point_control(x, xd, model):
    NB = model.nv
    xp1 = x[ : NB]
    xp2 = x [ NB : ]
    xdp1 = xd[ : NB ]
    xdp2 = xd[  NB : ]
    Fbar_inv, Fd = get_Fbar_inv_Fd(xp1, xp2, xdp1, xdp2, model)
    u_all = Fbar_inv @ (xd - Fd)
    u_real  = u_all[ NB : ] # might need a transpose

    return u_all, u_real