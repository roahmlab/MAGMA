from sympy import Matrix
from sympy import symbols
from sympy import chebyshevt
from sympy import diff
from sympy import lambdify
from .utils import apply_func_to_vector
import numpy as np


def cheb_diff(cheb_t, p):
    """
    Args:
        cheb_t (np.ndarray): Times at which we will evaluate the value of the function.
        p (int): Degree of the chebyshev polynomial
    """

    D = np.zeros((p+1, p+1))
    c = np.ones(cheb_t.shape)
    c[0] = 2
    c[-1] = 2

    for i in range(p+1):
        for j in range(p+1):
            if (i == 0 and j == 0):
               D[i,j] = (2 * p**2 + 1)/6
            elif( i == p and j == p):
               D[i,j] = -(2 * p**2 + 1)/6
            elif(i==j):
               D[i,j] = -cheb_t[i]/(2*(1 - cheb_t[i]**2)) 
            else:
               D[i,j] = c[i]/c[j] * (-1)**(i+j)/(cheb_t[i] - cheb_t[j])
    return D

def cheb_interp(Xi_col):
    """
    Given pseudo-spectral values computes the corresponding chebyshev coefficients.
    Args:
        Xi_col: np.ndarray: (p+1, 1)
    """
    p = len(Xi_col) - 1

    barc = np.ones(p+1)
    barc[0] = 2
    barc[-1] = 2

    coeffs = np.zeros(Xi_col.shape)
    for k in range(p+1):
        coeffs[k] = 2/(barc[k] * p) * np.dot(np.cos(k * np.pi * np.arange(p+1) / p), Xi_col/barc)
    return coeffs

def get_chebnodes_Ds(p):
    """
    Given the degree of a polynomial computes the chebyshev nodes and the differentiation matrices D and D^2.
    Args:
        p (int): Degree of the chebyshev polynomial
    """
    chebnodes = np.cos(np.pi * np.arange(p + 1) / p).reshape(-1, 1)
    D = cheb_diff(chebnodes,p)  # this is used to compute the first derivative
    D2 = np.linalg.matrix_power(D, 2)
    return chebnodes, D, D2

def get_q_func_q_mat(t, p):
    r = symbols('r')
    q_func = lambdify(r, Matrix([chebyshevt(i, r) for i in range(p+1)]), 'numpy')
    q_mat = apply_func_to_vector(q_func, t)
    return q_func, q_mat

def get_resultant_trajectory(ps_values, p, N, X0, Xf, t, q_mat):
    # ps_values: does not have initial and final node
    # solution: from scikits.odes
    aps_helper = np.reshape(ps_values, (p-1, N * 2), 'F')
    Xi = np.vstack([Xf.T, aps_helper, X0.T])

    result_traj = np.zeros(shape=(t.shape[0], 2*N))
    for ii in range(2 * N):
        result_traj[:, ii] = q_mat @ cheb_interp(Xi[:, ii])

    # # do the plotting
    num_states = result_traj.shape[1] // 2
    q_states = result_traj[:, :num_states]
    q_dot_states = result_traj[:, num_states:]
    return result_traj, q_states, q_dot_states

def get_q_qd_qdd(ps_values, p, N, X0, Xf, t, q_mat, D, D2):
    """
    Ouput:
    ======
    q: (len(time), N)
    qd: (len(time), N)
    qdd: (len(time), N)
    """
    ps_values_stacked = np.reshape(ps_values, (p-1, N * 2), 'F')
    Xi = np.vstack([Xf.T, ps_values_stacked, X0.T])
    dXi = np.dot(D, Xi)
    ddXi = np.dot(D2, Xi)

    q_states = np.zeros(shape = (t.shape[0], N) ) # q, qd qdd
    qd_states = np.zeros(shape = (t.shape[0], N) ) # q, qd qdd
    qdd_states = np.zeros(shape = (t.shape[0], N) ) # q, qd qdd

    for ii in range(N):
        q_states[:, ii] = q_mat @ cheb_interp(Xi[:, ii])
        qd_states[:, ii] = q_mat @ cheb_interp(dXi[:, ii])
        qdd_states[:, ii] = q_mat @ cheb_interp(ddXi[:, ii])

    return q_states, qd_states, qdd_states

# To be fixed(better naming)
def get_expanded_trajectory(x_ps, xd_ps, p, N, t, q_mat):
    n_time = t.squeeze().shape[0]
    X_t = np.zeros((2 * N, n_time))
    Xd_t = np.zeros((2 * N, n_time))
    U_real =  np.zeros((N, n_time))
    U_all = np.zeros((N, n_time))

    for ii in range(2 * N):
        X_t[ii, :] = q_mat @ cheb_interp( x_ps[:, ii] )
        Xd_t[ii, :] = q_mat @ cheb_interp( xd_ps[:, ii] )
    return X_t, Xd_t

# def cheb_int(chebnodes, p):
#     # normalization factor
#     barc = np.ones(p + 1)
#     barc[0] = 2
#     barc[-1] = 2

#     coeffs_mat = np.zeros((p + 1, p + 1))
#     for k in range(p + 1):
#         coeffs_mat[k, :] = 2 / (barc[k] * p) * np.cos(k * np.pi * np.arange(p + 1) / p) / barc

#     intmat_helper1 = np.zeros((p + 2, p + 1))
#     for j in range(p + 2):
#         for k in range(p + 1):
#             if j == 0:
#                 if k == 1:
#                     intmat_helper1[j, k] = -1/4
#                 else:
#                     intmat_helper1[j, k] = (-1)**(k + 1) / (k**2 - 1)
#             elif j == p - 1:
#                 if k == p - 2:
#                     intmat_helper1[j, k] = 1 / (2 * (p - 1))
#                 elif k == p:
#                     intmat_helper1[j, k] = -1 / (2 * (p - 1))
#             elif j == p and k == p - 1:
#                 intmat_helper1[j, k] = 1 / (2 * p)
#             elif j == p + 1 and k == p:
#                 intmat_helper1[j, k] = 1 / (2 * (p + 1))
#             else:
#                 if 0 < j < p:
#                     if j == 1:
#                         intmat_helper1[j, j - 1] = 1 / j
#                     else:
#                         intmat_helper1[j, j - 1] = 1 / (2 * j)
#                     intmat_helper1[j, j + 1] = -1 / (2 * j)

#     intmat_helper2 = np.zeros((p + 1, p + 2))
#     for k in range(p + 1):
#         intmat_helper2[k, :] = np.cos(np.arccos(chebnodes[k]) * np.arange(p + 2))

#     intmat = np.dot(np.dot(intmat_helper2, intmat_helper1), coeffs_mat)

#     return intmat

# def cheb_poly(p, s):

#     # normalization factor
#     barc = np.ones(p+1)
#     barc[0] = 2
#     barc[-1] = 2

#     coeffs_mat = np.zeros((p+1, p+1))
#     for k in range(p+1):
#         coeffs_mat[k,:] =  2/(barc[k] * p) * np.cos( k * np.pi * np.array(range(p+1))/p )/barc

#     r = symbols('r')
#     Tfunc = lambdify(r, [chebyshevt(i, r) for i in range(p+1)], 'numpy')
#     dTfunc = lambdify(r, [diff(chebyshevt(i, r), r, 1) for i in range(p+1)], 'numpy')
#     ddTfunc = lambdify(r, [diff(chebyshevt(i, r), r, 2) for i in range(p+1)], 'numpy')
#     dddTfunc = lambdify(r, [diff(chebyshevt(i, r), r, 3) for i in range(p+1)], 'numpy')

#     T = apply_func_to_vector(Tfunc, s).dot(coeffs_mat)
#     dT = apply_func_to_vector(dTfunc, s).dot(coeffs_mat)
#     ddT = apply_func_to_vector(ddTfunc, s).dot(coeffs_mat)
#     dddT = apply_func_to_vector(dddTfunc, s).dot(coeffs_mat)

#     return T, dT, ddT, dddT



if __name__ == "__main__":
    # Verifying cheb_poly
    # p = 5
    # s_values = np.array([2])
    # T, dT, ddT, dddT = cheb_poly(p, s_values)
    # print(T)
    # print(dT)
    # print(ddT)
    # print(dddT)

    # Verifying cheb_diff
    # p = 5
    # chebnodes = np.cos(np.linspace(0, np.pi, p + 1))
    # D = cheb_diff(chebnodes, p)
    # pprint(D)

    # Verifying cheb_int
    # p = 5
    # chebnodes = np.cos(np.linspace(0, np.pi, p + 1))
    # intmat = cheb_int(chebnodes, p)
    # print(intmat)

    # Verifying cheb_interp
    vals = np.array([0.1, 2, 3, 4, 5])
    coeffs = cheb_interp(vals)
    print(coeffs)