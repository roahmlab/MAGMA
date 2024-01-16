import numpy as np
from aghf.sym_gen import NM_2p_cm
import ipdb

def rhs(s, aps, D, D2, K, x0, xf, N, NB, result_ds, print_debug=False):
    """
    result_ds: numpy array: (N+1, 2 * NB)
    """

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
    # 4 x 12
    # result_ds = np.array(result_ds).T
    # 12 x 4 : (N + 1) x (2 * NB) -> the actual shape I desire for result_ds

    ds_helper = result_ds[1:-1, :]
    cout = ds_helper.T.flatten() # because of how flatten works in python 
                                 # as distinct from matlab
    # cout = cout[:, np.newaxis]
    # Not sure if the solver expects a column or row vector as an output of this function
    # print(np.linalg.norm(cout))
    # ipdb.set_trace()

    if print_debug:
        return cout, result_ds, x, dx, ddx, aps_helper
    return cout