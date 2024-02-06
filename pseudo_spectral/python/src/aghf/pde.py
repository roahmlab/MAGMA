import numpy as np
from aghf.sym_gen import NM_2p_cm
from utils.cheb import cheb_interp
from aghf.sym_gen import L_2p
import ipdb
import scipy.integrate as integrate
from aghf.rhs_computation import update_dxds_pino
from aghf.rhs_computation import update_L
from scipy.interpolate import interp1d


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

# @profile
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
    # ipdb.set_trace()   
    if print_debug:
        chebnodes = kwargs['chebnodes']
        q_func = kwargs['q_func']        
        integrand_lambda = lambda t: integrand_act_pino(t, q_func, x, dx, k, NB, model)
        # ipdb.set_trace()
        actional = integrate.quad(integrand_lambda, chebnodes[-1], chebnodes[0], epsabs=1e-10, epsrel=1e-10,)[0]
        print("s_value value: %f norm(dxds): %f Actional: %f" % (s, np.linalg.norm(cout), actional))
        # print("s_value value: %f norm(dxds): %f Actional: %f" % (s, np.linalg.norm(cout), 0))

    return cout

# @profile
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

    # New call: fast computation of D_dot and d
    # ipdb.set_trace()
    aghf_wrapper.update_NMT(x, dx, ddx, Nt, dx_ds)

    # ipdb.set_trace()
    ds_helper = dx_ds[1 : -1, :]
    cout = ds_helper.T.flatten()
    # cout = ds_helper.flatten()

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
    # ipdb.set_trace()
    return L_store[0] # ....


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
    # ipdb.set_trace()
    return L_2p(x1, x2, x3, x4, dx1, dx2, dx3, dx4, K)

def generate_line_ic(N, NB, x0, xf, D):
    # x0 : col vector
    # xf : col vector
    Nt = N + 1
    init_ps = np.zeros(shape=(Nt, NB))
    for ii in range(NB):
        curr_init_x = np.linspace(xf[ii][0], x0[ii][0], Nt)
        init_ps[:, ii] = curr_init_x
    
    init_dps = D @ init_ps
    # ipdb.set_trace()
    init_aps_stacked = np.hstack((init_ps[1:-1, :], init_dps[1:-1, :]))
    init_aps = init_aps_stacked.T.flatten()

    return init_aps, init_aps_stacked

def generate_ic_from_q_traj(q, chebnodes, D):
    # The trajectory is only generated from q, qdot is computed using D
    # Input:
    # -----
    # q: (Nt, NB)
    # chebnodes: (r, 1)
    # D : ( Nt, Nt )
    # Output:
    # interp_q: (r, NB)
    # interp_dq: (r, NB)

    n_arm_samples = q.shape[0]
    t_arm = np.linspace(0, 2, n_arm_samples)
    query_times = chebnodes.squeeze() + 1
    interp_q = interpolate_matrix(q, t_arm, query_times) # (r, NB)
    interp_dq = D @ interp_q

    init_aps = np.hstack( ( interp_q[1 : -1, :], interp_dq[ 1 : -1, : ] ) )
    init_aps = init_aps.T.flatten()


    return interp_q, interp_dq, init_aps, query_times, t_arm


# Will move this function elsewhere later
def interpolate_matrix(matrix, times, query_times):
    """
    Interpolate a matrix of values over time.

    Parameters:
    - matrix (numpy.ndarray): Matrix of values with dimensions (N_values, N_dimension).
    - times (numpy.ndarray): Time vector corresponding to the rows of the matrix.
    - query_times (numpy.ndarray): Times at which interpolation is required.

    Returns:
    - numpy.ndarray: Interpolated values at the specified query times with dimensions (len(query_times), N_values).
    """

    # Check if the input matrix and times have compatible dimensions
    if matrix.shape[0] != len(times):
        raise ValueError("The number of rows in the matrix must be equal to the length of the times vector.")

    # Initialize an empty array to store the interpolated values
    interpolated_values = np.zeros((len(query_times), matrix.shape[1]))

    # Perform interpolation for each dimension separately
    for i in range(matrix.shape[1]):
        # Create an interpolation function for the i-th dimension
        interpolator = interp1d(times, matrix[:, i], kind='linear', fill_value="extrapolate")

        # Interpolate values at the specified query times for the i-th dimension
        interpolated_values[:, i] = interpolator(query_times)

    return interpolated_values

def right_hand_side_scikits(s_value, aps, dxds, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args):
    # In the format that scikits expects
    res = rhs_pde_pino_cpp(s_value, aps, D, D2, k, x0, xf, N, NB, result_ds, aghf_wrapper, **extra_args)
    for ii in range(dxds.shape[0]):
        dxds[ii] = res[ii]