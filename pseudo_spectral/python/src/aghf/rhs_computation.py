import numpy as np
import pinocchio as pin
import ipdb

# Original version
# @profile
def update_D_dot(model, q, dx_p1, NB, D_dot, data):
    # Copied from Bohao's c++ implementation
    # https://github.com/Cfather/DRD/blob/main/differentiate/pinocchio/differentiate_Hdot_mex.cpp
    indicator = np.zeros(NB)
    zeros_ = np.zeros(NB)
    temp_g = model.gravity.linear.copy()
    model.gravity.linear = np.zeros(3)
    for ii in range(NB):
        indicator[ii] = 1.0
        rnea_partial_dq, _, _ = pin.computeRNEADerivatives(model, data, q, zeros_, indicator)
        D_dot[:, ii] = rnea_partial_dq @ dx_p1
        # ipdb.set_trace()
        indicator[ii] = 0.0
    
    # Leave model gravity's unmodofied
    model.gravity.linear = temp_g
    return D_dot

# def update_D_dot(model, q, dx_p1, NB, D_dot, data):
#     # Copied from Bohao's c++ implementation
#     # https://github.com/Cfather/DRD/blob/main/differentiate/pinocchio/differentiate_Hdot_mex.cpp
#     indicator = np.zeros(NB)
#     zeros_ = np.zeros(NB)
#     temp_g = model.gravity.linear.copy()
#     model.gravity.linear = np.zeros(3)
#     big_rnea_partial_dq = np.zeros(shape=(NB*NB, NB))
#     for ii in range(NB):
#         indicator[ii] = 1.0
#         rnea_partial_dq, _, _ = pin.computeRNEADerivatives(model, data, q, zeros_, indicator)
#         big_rnea_partial_dq[ ii * NB : (ii+1) * NB, :] = rnea_partial_dq
#         # D_dot[:, ii] = rnea_partial_dq @ dx_p1
#         # ipdb.set_trace()
#         indicator[ii] = 0.0
    
#     # Leave model gravity's unmodofied
#     model.gravity.linear = temp_g
#     return D_dot

# @profile
def update_dxds_pino(model, Nt, NB, k, x, xd, xdd, dx_ds):
    """
    Input:
    ------
    model: pinocchio model
    Nt: number of nodes + 1 = N + 1
    NB : number of bodies
    k : for the riemannian metric
    x : (Nt, 2 * NB)
    xd : (Nt, 2 * NB)
    xdd: (Nt, 2*NB)
    Inputs that will be updated in-place:
    -------------------------------------
    dx_ds = (Nt, 2*NB)
    """

    zeros_ = np.zeros(NB)
    data = model.createData()
    D_dot = 0 * np.eye(NB)
    # N = np.zeros(Nt, 2*NB)
    # M = np.zeros(Nt, 2*NB)
    # dx_ds = np.zeros(Nt, 2*NB)

    # Potentially slow for loop
    for ii in range(Nt):
        # Extract states for a node
        # ipdb.set_trace()
        q = x[ ii, : NB]
        v = x[ii, NB : 2 * NB]
        dx_p1 = xd[ii, : NB]
        acc = xd[ii, NB : 2 * NB]
        xddp1 = xdd[ii, : NB]
        xddp2 = xdd[ii, NB : 2 * NB]

        dFD_dq, dFD_dqd, dFD_dtau = pin.computeABADerivatives(model, data, q, v, zeros_)
        C_bar = pin.nonLinearEffects(model, data, q, v)
        dCbar_dq, dCbar_dv,rnea_partial_da = pin.computeRNEADerivatives(model, data, q, v, zeros_)
        Cbar_dot = dCbar_dq@dx_p1 + dCbar_dv@acc

        # Get D and D_dot
        D = data.M
        update_D_dot(model, q, dx_p1, NB, D_dot, data) #in-place modifies D_dot

        # Compute N M
        N_p2p3p4_pino = np.zeros((NB,Nt))
        N_Ginv_d_dt_dL_dxd = np.zeros((NB,Nt))
        # N = np.zeros((2*NB,Nt))
        # M = np.zeros((2*NB,Nt))
        # NM = np.zeros((2*NB,Nt))

        N_p2p3p4_pino_p1 = -dFD_dtau @ dFD_dtau @ dFD_dqd.T
        N_p2p3p4_pino_p2 = - 2 * D @ C_bar - 2 * D.T @ D @ acc
        N_p2p3p4_pino = N_p2p3p4_pino_p1 @ N_p2p3p4_pino_p2

        N_Ginv_d_dt_dL_dxd = 2*dFD_dtau @ dFD_dtau @ \
            (D_dot @ D @ acc + D_dot @ C_bar + \
            D.T @ D_dot @ acc + D.T @ D @ xddp2 + D.T @ Cbar_dot )
        
        N_p1 = 	2*( xddp1 - acc )
        N_p2 = N_Ginv_d_dt_dL_dxd + N_p2p3p4_pino

        M_p1 = k * np.zeros((NB,))
        M_p2 = k*2*dFD_dtau @ dFD_dtau @ (dx_p1 - v)
        dx_ds[ii, 0 : NB] = N_p1 + M_p1
        dx_ds[ii, NB : 2 * NB] = N_p2 + M_p2
        # ipdb.set_trace()
    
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
    # ipdb.set_trace()