from run_urdf import run_croco
import numpy as np
import math
from run_urdf import gen_init_guess
import pinocchio as pin
import os
import ipdb
from scipy.interpolate import interp1d
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt


def ode_fwd_integrate(t, x, U_sol, time_u, model, X, time_x, k_pos, k_vel):
    """
    Args:
        t: float: time
        x: np.array: (2*N,) : state vector
        U_sol: np.array: ( len(t), N) : control signal matrix
        time_u: np.array: ( len(t),) : time vector for U_sol
        model: pinocchio.Model: model of the system
        X: np.array: ( len(t), 2*N) : desired trajectory first n columns correspond to q, next n cols to qd
        time_x: np.array: ( len(t),) : time vector for X
        k_pos: float: proportional gain for position error
        k_vel: float: proportional gain for velocity error

    """
    N = model.nv
    q = x[ : N]
    qd = x[N : ]
    u_curr = get_u_curr(t, x, U_sol, time_u, model, X, time_x, k_pos, k_vel)
    data = model.createData()
    qdd = pin.aba(model, data,  q, qd, u_curr)

    dxdt = np.concatenate( (qd, qdd ) ) # this might be super slow
    return dxdt

def get_u_curr(t, x, U_sol, time_u, model, X, time_x, k_pos, k_vel):
    """
    Args:
        t: float: time
        x: np.array: (2*N,) : state vector
        U_sol: np.array: ( len(t), N) : control signal matrix
        time_u: np.array: ( len(t),) : time vector for U_sol
        model: pinocchio.Model: model of the system
        X: np.array: ( len(t), 2*N) : desired trajectory first n columns correspond to q, next n cols to qd
        time_x: np.array: ( len(t),) : time vector for X
        k_pos: float: proportional gain for position error
        k_vel: float: proportional gain for velocity error

    """    
    N = model.nv
    q = x[ : N]
    qd = x[N : ]
    u_extracted = interp1d(time_u, U_sol.T, kind='linear', fill_value='extrapolate')(t)
    # u_extracted = U_interp.reshape(-1)

    x_des = interp1d(time_x, X.T, kind='linear', fill_value='extrapolate')(t)
    # ipdb.set_trace()
    err_pos = q - x_des[ : N]
    err_vel = qd - x_des[N : ]
    u_curr = u_extracted - k_pos * err_pos - k_vel * err_vel
    return u_curr