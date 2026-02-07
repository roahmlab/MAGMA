from sympy import Matrix
from sympy import symbols
from sympy import chebyshevt
from sympy import diff
from sympy import lambdify
from utils.extra import apply_func_to_vector
import numpy as np

def cheb_poly(N, s):

    # normalization factor
    barc = np.ones(N+1)
    barc[0] = 2
    barc[-1] = 2

    coeffs_mat = np.zeros((N+1, N+1))
    for k in range(N+1):
        coeffs_mat[k,:] =  2/(barc[k] * N) * np.cos( k * np.pi * np.array(range(N+1))/N )/barc

    r = symbols('r')
    Tfunc = lambdify(r, [chebyshevt(i, r) for i in range(N+1)], 'numpy')
    dTfunc = lambdify(r, [diff(chebyshevt(i, r), r, 1) for i in range(N+1)], 'numpy')
    ddTfunc = lambdify(r, [diff(chebyshevt(i, r), r, 2) for i in range(N+1)], 'numpy')
    dddTfunc = lambdify(r, [diff(chebyshevt(i, r), r, 3) for i in range(N+1)], 'numpy')

    T = apply_func_to_vector(Tfunc, s).dot(coeffs_mat)
    dT = apply_func_to_vector(dTfunc, s).dot(coeffs_mat)
    ddT = apply_func_to_vector(ddTfunc, s).dot(coeffs_mat)
    dddT = apply_func_to_vector(dddTfunc, s).dot(coeffs_mat)

    return T, dT, ddT, dddT


def cheb_diff(chebnodes, N_q):
    D = np.zeros((N_q+1, N_q+1))
    c = np.ones(chebnodes.shape)
    c[0] = 2
    c[-1] = 2

    for i in range(N_q+1):
        for j in range(N_q+1):
            if (i == 0 and j == 0):
               D[i,j] = (2 * N_q**2 + 1)/6
            elif( i == N_q and j == N_q):
               D[i,j] = -(2 * N_q**2 + 1)/6
            elif(i==j):
               D[i,j] = -chebnodes[i]/(2*(1 - chebnodes[i]**2)) 
            else:
               D[i,j] = c[i]/c[j] * (-1)**(i+j)/(chebnodes[i] - chebnodes[j])
    return D

def cheb_int(chebnodes, N):
    # normalization factor
    barc = np.ones(N + 1)
    barc[0] = 2
    barc[-1] = 2

    coeffs_mat = np.zeros((N + 1, N + 1))
    for k in range(N + 1):
        coeffs_mat[k, :] = 2 / (barc[k] * N) * np.cos(k * np.pi * np.arange(N + 1) / N) / barc

    intmat_helper1 = np.zeros((N + 2, N + 1))
    for j in range(N + 2):
        for k in range(N + 1):
            if j == 0:
                if k == 1:
                    intmat_helper1[j, k] = -1/4
                else:
                    intmat_helper1[j, k] = (-1)**(k + 1) / (k**2 - 1)
            elif j == N - 1:
                if k == N - 2:
                    intmat_helper1[j, k] = 1 / (2 * (N - 1))
                elif k == N:
                    intmat_helper1[j, k] = -1 / (2 * (N - 1))
            elif j == N and k == N - 1:
                intmat_helper1[j, k] = 1 / (2 * N)
            elif j == N + 1 and k == N:
                intmat_helper1[j, k] = 1 / (2 * (N + 1))
            else:
                if 0 < j < N:
                    if j == 1:
                        intmat_helper1[j, j - 1] = 1 / j
                    else:
                        intmat_helper1[j, j - 1] = 1 / (2 * j)
                    intmat_helper1[j, j + 1] = -1 / (2 * j)

    intmat_helper2 = np.zeros((N + 1, N + 2))
    for k in range(N + 1):
        intmat_helper2[k, :] = np.cos(np.arccos(chebnodes[k]) * np.arange(N + 2))

    intmat = np.dot(np.dot(intmat_helper2, intmat_helper1), coeffs_mat)

    return intmat

def cheb_interp(vals):
    N = len(vals) - 1

    barc = np.ones(N+1)
    barc[0] = 2
    barc[-1] = 2

    coeffs = np.zeros(vals.shape)
    for k in range(N+1):
        coeffs[k] = 2/(barc[k] * N) * np.dot(np.cos(k * np.pi * np.arange(N+1) / N), vals/barc)
    return coeffs

def get_chebnodes_Ds(N):
    chebnodes = np.cos(np.pi * np.arange(N + 1) / N).reshape(-1, 1)
    D = cheb_diff(chebnodes,N)  # this is used to compute the first derivative
    D2 = np.linalg.matrix_power(D, 2)
    return chebnodes, D, D2    

def get_q_func_q_mat(t, N):
    r = symbols('r')
    q_func = lambdify(r, Matrix([chebyshevt(i, r) for i in range(N+1)]), 'numpy')
    q_mat = apply_func_to_vector(q_func, t)
    return q_func, q_mat

def get_resultant_trajectory(ps_values, N, NB, x0, xf, t, q_mat):
    # ps_values: does not have initial and final node
    # solution: from scikits.odes
    aps_helper = np.reshape(ps_values, (N-1, NB * 2), 'F')
    x = np.vstack([xf.T, aps_helper, x0.T])

    result_traj = np.zeros(shape=(t.shape[0], 2*NB))
    for ii in range(2 * NB):
        result_traj[:, ii] = q_mat @ cheb_interp(x[:, ii])

    # # do the plotting
    num_states = result_traj.shape[1] // 2
    q_states = result_traj[:, :num_states]
    q_dot_states = result_traj[:, num_states:]
    return result_traj, q_states, q_dot_states

def get_q_qd_qdd(ps_values, N, NB, x0, xf, t, q_mat, D, D2):
    """
    Ouput:
    ======
    q: (len(time), NB)
    qd: (len(time), NB)
    qdd: (len(time), NB)
    """
    aps_helper = np.reshape(ps_values, (N-1, NB * 2), 'F')
    x = np.vstack([xf.T, aps_helper, x0.T])
    xd = np.dot(D, x)
    xdd = np.dot(D2, x)

    q_states = np.zeros(shape = (t.shape[0], NB) ) # q, qd qdd
    qd_states = np.zeros(shape = (t.shape[0], NB) ) # q, qd qdd
    qdd_states = np.zeros(shape = (t.shape[0], NB) ) # q, qd qdd

    for ii in range(NB):
        q_states[:, ii] = q_mat @ cheb_interp(x[:, ii])
        qd_states[:, ii] = q_mat @ cheb_interp(xd[:, ii])
        qdd_states[:, ii] = q_mat @ cheb_interp(xdd[:, ii])

    return q_states, qd_states, qdd_states
    
def get_expanded_trajectory(x_ps, xd_ps, N, NB, t, q_mat):
    n_time = t.squeeze().shape[0]
    X_t = np.zeros((2 * NB, n_time))
    Xd_t = np.zeros((2 * NB, n_time))
    U_real =  np.zeros((NB, n_time))
    U_all = np.zeros((NB, n_time))

    for ii in range(2 * NB):
        X_t[ii, :] = q_mat @ cheb_interp( x_ps[:, ii] )
        Xd_t[ii, :] = q_mat @ cheb_interp( xd_ps[:, ii] )
    return X_t, Xd_t

if __name__ == "__main__":
    # Verifying cheb_poly
    # N = 5
    # s_values = np.array([2])
    # T, dT, ddT, dddT = cheb_poly(N, s_values)
    # print(T)
    # print(dT)
    # print(ddT)
    # print(dddT)

    # Verifying cheb_diff
    # N_q = 5
    # chebnodes = np.cos(np.linspace(0, np.pi, N_q + 1))
    # D = cheb_diff(chebnodes, N_q)
    # pprint(D)

    # Verifying cheb_int
    # N = 5
    # chebnodes = np.cos(np.linspace(0, np.pi, N + 1))
    # intmat = cheb_int(chebnodes, N)
    # print(intmat)

    # Verifying cheb_interp
    vals = np.array([0.1, 2, 3, 4, 5])
    coeffs = cheb_interp(vals)
    print(coeffs)