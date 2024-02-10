import numpy as np
from aghf.sym_gen import NM_2p_cm
from utils.cheb import cheb_interp
from aghf.sym_gen import L_2p
import ipdb
import scipy.integrate as integrate
from aghf.rhs_computation import update_dxds_pino
from aghf.rhs_computation import update_L
from scipy.interpolate import interp1d
from .utils import interpolate_matrix
import pinocchio as pin

def rhs_pde_pino_cpp(s, aps, D, D2, k, x0, xf, N, NB, dx_ds, aghf_wrapper, **kwargs):
    print_debug = kwargs.get('print_debug', False)

    # state of the RHS of the PDEPE that represents the AGHF
    aps_helper = np.reshape(aps, (N-1, NB * 2), 'F')

    # Concatenate xf, aps_helper, and x0 along the first axis
    # x = np.concatenate((xf.reshape(-1, 1), aps_helper, x0.reshape(-1, 1)), axis=0)
    # ipdb.set_trace()
    x = np.vstack([xf.T, aps_helper, x0.T])
    # print("x.shape: ", x.shape)
    # print("dx_ds.shape: ", dx_ds.shape)
    # Assuming D and D2 are matrices
    dx = np.dot(D, x).astype(dtype=np.double, order='F')
    # ipdb.set_trace()
    ddx = np.dot(D2, x).astype(dtype=np.double, order='F')
    # result_dx_ds = result_dx_ds.astype(dtype=np.double, order='F')
    Nt = N + 1

    aghf_wrapper.update_NMT(x, dx, ddx, Nt, dx_ds)

    ds_helper = dx_ds[1 : -1, :]
    cout = ds_helper.T.flatten()

    if print_debug:
        chebnodes = kwargs['chebnodes']
        q_func = kwargs['q_func']
        model = kwargs['model']
        log_fn = kwargs['log_fn']
        integrand_lambda = lambda t: integrand_act_pino(t, q_func, x, dx, k, NB, model)
        # ipdb.set_trace()
        actional = integrate.quad(integrand_lambda, chebnodes[-1], chebnodes[0], epsabs=1e-10, epsrel=1e-10,)[0]
        log_string = "s_value value: %f norm(dxds): %f Actional: %f" % (s, np.linalg.norm(cout), actional)
        print(log_string)
        with open(log_fn, 'a') as log_file:
            print(log_string, file=log_file)
    return cout

def integrand_act_pino(t, q_func, a_ps, daps_ds, k, NB, model):
    base_time = q_func(t).squeeze()
    x = np.zeros(shape=(1, 2 * NB))
    xd = np.zeros(shape=(1, 2 * NB))

    for ii in range(2 * NB):
        x[0, ii] = base_time @ cheb_interp(a_ps[:, ii])
        xd[0, ii] = base_time @ cheb_interp(daps_ds[:, ii])
    L_store = np.zeros(1) # ...
    update_L(x, xd, k, NB, 1, model, L_store)

    return L_store[0]

def right_hand_side_scikits(s_value, aps, dxds, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args):
    # In the format that scikits expects
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]

# This will be computed in c++ soon.
def update_L(x, xd, k, NB, Nt, model, L_store):
    """
    Update input:
    ------------
    L_store: (Nt,)
    """
    tau = np.zeros(NB)
    xd_minus_Fd = np.zeros(2 * NB)
    k_diag = np.eye(NB) * k
    G = np.eye(2 * NB)
    D = np.eye(NB)
    data = model.createData() # maybe this call is expensive and can be called only once
    G[ : NB, : NB ] = k_diag

    for ii in range(Nt):
        xp1 = x[ ii, : NB]
        xp2 = x[ii, NB : 2 * NB]
        xdp1 = xd[ii, : NB]
        xdp2 = xd[ii, NB : 2 * NB]        
        
        ddq = pin.aba(model, data,  xp1, xp2, tau)
        xd_minus_Fd[: NB] = xdp1 - xp2
        xd_minus_Fd[NB : 2 * NB] = xdp2 - ddq
        
        # Compute the mass matrix and update G
        pin.crba(model, data, xp1)
        # ipdb.set_trace()
        # data.M[: model.nv,  : model.nv] = np.tril(data.M[:model.nv, :model.nv].T)
        D[:, :] = data.M
        # ipdb.set_trace()
        G[model.nv:model.nv + model.nv, model.nv:model.nv + model.nv] = np.dot(D, D)

        L_store[ii] = xd_minus_Fd.T @ G @ xd_minus_Fd
