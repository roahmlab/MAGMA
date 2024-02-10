from .utils import interpolate_matrix
import numpy as np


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