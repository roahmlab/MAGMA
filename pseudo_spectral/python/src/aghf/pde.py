import numpy as np
from aghf.sym_gen import NM_2p_cm
from utils.cheb import cheb_interp
from aghf.sym_gen import L_2p
import ipdb
import scipy.integrate as integrate
from aghf.rhs_computation import update_dxds_pino


def rhs_pde(s, aps, D, D2, K, x0, xf, N, NB, result_ds, **kwargs):
    """
    result_ds: numpy array: (N+1, 2 * NB)
    """
    print_debug = kwargs.get('print_debug', False)

    # RHS of the PDEPE that represents the AGHF
    aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')

    # Concatenate xf, aps_helper, and x0 along the first axis
    # x = np.concatenate((xf.reshape(-1, 1), aps_helper, x0.reshape(-1, 1)), axis=0)
    x = np.vstack([xf.T, aps_helper, x0.T])

    # Assuming D and D2 are matrices
    dx = np.dot(D, x)
    ddx = np.dot(D2, x)
    
    NM_2p_cm(x[:, 0], x[:, 1], x[:, 2], x[:, 3],
                    dx[:, 0], dx[:, 1], dx[:, 2], dx[:, 3],
                    ddx[:, 0], ddx[:, 1], ddx[:, 2], ddx[:, 3], K, result_ds)
    ipdb.set_trace()
    # 12 x 4 : (N + 1) x (2 * NB) -> the actual shape I desire for result_ds

    ds_helper = result_ds[1:-1, :]
    cout = ds_helper.T.flatten() # because of how flatten works in python 
                                 # as distinct from matlab

    if print_debug:
        chebnodes = kwargs['chebnodes']
        q_func = kwargs['q_func']
        integrand_lambda = lambda t: integrand_act(t, q_func, x, dx, K)
        actional = integrate.quad(integrand_lambda, chebnodes[-1], chebnodes[0])[0]
        # compute for all time
        # ipdb.set_trace()
        print("s_value value: %f norm(dyds): %f Act: %f" % (s, np.linalg.norm(cout), actional))
    return cout

def rhs_pde_pino(s, aps, D, D2, k, x0, xf, N, NB, dx_ds, model, **kwargs):
    print_debug = kwargs.get('print_debug', False)

    # state of the RHS of the PDEPE that represents the AGHF
    aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')
    # Concatenate xf, aps_helper, and x0 along the first axis
    # x = np.concatenate((xf.reshape(-1, 1), aps_helper, x0.reshape(-1, 1)), axis=0)
    x = np.vstack([xf.T, aps_helper, x0.T])

    # Assuming D and D2 are matrices
    dx = np.dot(D, x)
    ddx = np.dot(D2, x)
    Nt = N + 1
    update_dxds_pino(model, Nt, NB, k, x, dx, ddx, dx_ds)

    ds_helper = dx_ds[1 : -1, :]
    cout = ds_helper.T.flatten() # because of how flatten works in python 
                                 # as distinct from matlab    
    if print_debug:
        print("debugging not implemented!")
        print("s_value value: %f norm(dxds): %f norm(x): %f" % (s, np.linalg.norm(cout), np.linalg.norm(x)))

    return cout

def integrand_act(t, q_func, x, dx, K):
    # if t is a vector and change some things the lagrangian 
    # integration could be faster

    # act = L_2p(x1,x2,x3,x4,dx1,dx2,dx3,dx4,K);
    # ipdb.set_trace()
    basis_time = q_func(t).squeeze()

    # % evaluation of x at t
    x1 = basis_time @ cheb_interp(x[:, 0])
    x2 = basis_time @ cheb_interp(x[:, 1])
    x3 = basis_time @ cheb_interp(x[:, 2])
    x4 = basis_time @ cheb_interp(x[:, 3])

    dx1 = basis_time @ cheb_interp(dx[:, 0])
    dx2 = basis_time @ cheb_interp(dx[:, 1])
    dx3 = basis_time @ cheb_interp(dx[:, 2])
    dx4 = basis_time @ cheb_interp(dx[:, 3])
    return L_2p(x1, x2, x3, x4, dx1, dx2, dx3, dx4, K)
