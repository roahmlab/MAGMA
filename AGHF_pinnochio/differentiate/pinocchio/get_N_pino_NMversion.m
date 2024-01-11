function [N,N_Ginv_d_dt_dL_dxd, N_p2p3p4_pino,varargout] = get_N_pino_NMversion(urdf_filename, q, qd,qd2, qdd, qddd,...
                    NB, jtype, Xtree, parent, I, transmissionInertia)
% This function that uses pinnochio to compute N for the AGHF PDE evaluation
    
    [dFD_dq,dFD_dqd,dFD_dtau,C_bar,...
        Cbar_dot] = AGHF_N_terms_pinnochio_mex_NMver(urdf_filename, q, qd,qd2, qdd);

    [D,D_dot] = getD_dot_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, q, qd2);

    Nt = size(q,2);
    
    N_p2p3p4_pino = zeros(NB,Nt);
    N_Ginv_d_dt_dL_dxd = zeros(NB,Nt);
    N = zeros(NB,Nt);

    for i = 1:Nt
        %Computing N_{p2p3p4}
        N_p2p3p4_pino(:,i) = -dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*dFD_dqd(:,:,i)'*(-2*D(:,:,i)*C_bar(:,i) - 2*D(:,:,i)'*D(:,:,i)*qdd(:,i));
        
        %Computing N_{Ginv*d/dt(dL/dxd)}
        N_Ginv_d_dt_dL_dxd(:,i) = 2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*...
                                (D_dot(:,:,i)*D(:,:,i)*qdd(:,i) + D_dot(:,:,i)*C_bar(:,i) + ...
                                D(:,:,i)'*D_dot(:,:,i)*qdd(:,i) + D(:,:,i)'*D(:,:,i)*qddd(:,i) + D(:,:,i)'*Cbar_dot(:,i));
    
        N(:,i) = N_Ginv_d_dt_dL_dxd(:,i) + N_p2p3p4_pino(:,i);
    end

    varargout{1} = dFD_dtau;


end