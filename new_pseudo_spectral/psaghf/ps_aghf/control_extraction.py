import pinocchio as pin
import numpy as np

def compute_u_matrix_static(q, qd, qdd, model, num_threads=1):
    """
    Args:
        q: np.ndarray: (len(t), N)
        qd: np.ndarray: (len(t), N)
        qdd: np.ndarray: (len(t), N)
        model: pin.Model: model of the robot
        dt: float: time step to discretize time
        t: time at which we want values of the trajectory, 
            has to be [-1, 1] : np.ndarray (l,)
        num_threads: int: number of threads to use in the computation
    Returns:
        tau: np.ndarray: (len(t), N)
    """
    # Pinocchio expects matrices to be (N, batch_size)
    q = q.T
    qd = qd.T
    qdd = qdd.T
    pool = pin.ModelPool(model)
    # num_threads = pin.omp_get_max_threads()
    num_threads = 1
    tau = pin.rnea(num_threads, pool, q, qd, qdd)
    tau = tau.T
    return tau

def compute_u_sq_doubleint(qdd, dt):
    """
    Args:
        qdd: np.ndarray: (len(t), N)
        dt: float
    """
    # compute u_sq
    norm_u_real = np.sum(qdd * qdd, axis=1)
    # riemman sum to integrate
    u_sq = dt * np.sum(norm_u_real)
    return u_sq

def compute_u_sq_spiral(q, qd, qdd, dt, A, B):
    """
    This function assumes that B = [0; b]
    """
    X_spec_t = np.hstack((q, qd))
    res = A[1, :].reshape(1, -1) @ X_spec_t.T
    u = ( qdd - res.T ) / B[1][0]
    u = u.reshape(-1)
    u_sq = np.sum(u * u, axis=0) * dt
    return u_sq
