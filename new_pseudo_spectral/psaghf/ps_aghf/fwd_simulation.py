# provisionary functions to forward simulate

import numpy as np
import pinocchio as pin
from scipy.interpolate import interp1d
from .aghf import PostAghf
from .utils import load_from_pickle
import ipdb


# unorganized functions related to fwd simulation

# 1. read a pickle and instantiate a PostAghf object
# 2. generate the U for a desired dt
# 3. Obtain the trajectory for that dt
# 4. Obtain X0, Xf
# 5. Simulate the system with u and a controller

""" SOMETHING LIKE THIS(MATLAB)
NB = size(x, 1) / 2;
q = x( 1 : NB );
qd = x( NB + 1 : 2 * NB);
u_extracted = interp1(time_u, U_sol.', t).';
x_des = interp1(time_x, X, t).';
% err = x - x_des;
err_pos = x(1:NB) - x_des(1:NB);
err_vel = x(NB+1 : 2*NB) - x_des(NB + 1 : 2*NB);

u_curr = u_extracted - p_pos * err_pos - p_vel * err_vel;

qdd = differentiate_FDab_mex(which(urdf_fn), q, qd, u_curr);
dxdt = [qd; qdd];

"""

# t_simul = [-1, 1]
# lam_ode = lambda tau, x: ode_fwd_integrate(tau, x, last_U_real, t, model)
# solution = solve_ivp(lam_ode, t_simul, x0.squeeze(), method='RK45', t_eval=t)
# q_fwd = solution.y[ : NB, :].T
# qd_fwd = solution.y[NB :, :].T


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


def run_fwd_simulation(fp_pickle, s_query, dt, t):
    result = load_from_pickle(fp_pickle)
    post_aghf = PostAghf(fp_pickle)
    sol = result.sol
    num_trajectories = sol.shape[0]
    s_span = result.s_span
    real_s_span = s_span[ : num_trajectories]
    idx = np.argmin( np.abs( real_s_span - s_query ) )
    print("Actual s: ", real_s_span[idx])

    ps_values = sol[idx, :]
    q, qd, qdd = post_aghf.get_q_qd_qdd(ps_values, t)
    tau = post_aghf.compute_u_matrix(q, qd, qdd)

    return