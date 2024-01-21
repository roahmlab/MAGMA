function [NM,varargout] = get_NM_barrier_pino_v2(urdf_filename, x,xd,xdd,k,...
                    NB, jtype, Xtree, parent, I, transmissionInertia,...
                    barr_func,dbarr_dx_func,FK_info)
    %Outputs
    % NM -- N_x x N_t array of form [NM(t1),NM(t2),...NM(tf)]

    %Inputs
    %x -- N_x x N_t array of form [x(t1),x(t2),...x(tf)]
    %note that x(t1) = [q_{1}(t1);...;q_{N_x/2}(t1);dq_{1}(t1);...;dq_{N_x/2}(t1)]
    %xd -- N_x x N_t array of form [xd(t1),xd(t2),...xd(tf)]
    %xdd -- N_x x N_t array of form [xdd(t1),xdd(t2),...xdd(tf)]
    %k - integer that is the AGHF penalty term
    %urdf_filename - name of URDF used

    % This function that uses pinnochio to compute NM for the AGHF PDE evaluation
    
    xp1 = x(1:NB,:);
    xp2 = x(NB+1:2*NB,:);
    xdp1 = xd(1:NB,:);
    xdp2 = xd(NB+1:2*NB,:);
    xddp2 = xdd(NB+1:end,:);  
    
    %if FK_info has stuff in it, use those functions to compute the FK for
    %all the q's and qd's.
    if ~isempty(FK_info)
        FK_n = FK_info.FK(x);
        dFK_dx_raw = FK_info.dFK_dx_reshaped(x); 
        dFK_dx_n = permute(reshape(dFK_dx_raw,2,2,[]),[2,1,3]);
    end


    %ideally FK would get returned here in FK_info
    [dFD_dq,dFD_dqd,dFD_dtau,C_bar,...
        Cbar_dot] = AGHF_N_terms_pinnochio_mex_NMver(urdf_filename, xp1, xp2, xdp1, xdp2);


    [D,D_dot] = getD_dot_crb_coder_mex(NB, jtype, Xtree, parent, I, transmissionInertia, xp1, xdp1);

    k_inv_diag = diag(1/k*ones(NB,1));
    k_diag = diag(k*ones(NB,1));
    Nt = size(xp1,2);
    
    N_p2p3p4_pino = zeros(NB,Nt);
    N_Ginv_d_dt_dL_dxd = zeros(NB,Nt);
    N = zeros(2*NB,Nt);
    M = zeros(2*NB,Nt);
    NM = zeros(2*NB,Nt);
    Ginv_dL_dxd = zeros(2*NB,Nt);
    Ginv_d_dt_dL_dxd = zeros(2*NB,Nt);

    barr = zeros(1,Nt);
    dbarr_dx = zeros(2*NB,Nt);
    dbarr_dt = zeros(1,Nt);


    for i = 1:Nt
        %if no FK_info assume it's a non FK barrier function
        if isempty(FK_info)
            continue
        else
            barr(1,i) = barr_func(FK_n(:,i));
            dbarr_dx(:,i) = dbarr_dx_func(FK_n(:,i),dFK_dx_n(:,:,i),barr(1,i));
            dbarr_dt(1,i) = dbarr_dx(:,i).'*xd(:,i);
        end
        
        %Computing G_inv and G
        G_inv = blkdiag(k_inv_diag, dFD_dtau(:,:,i)*dFD_dtau(:,:,i));
        G = blkdiag(k_diag, D(:,:,i)*D(:,:,i));
        
        %Computing N_{p2p3p4}
        N_p2p3p4_pino(:,i) = -dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*dFD_dqd(:,:,i)'*(-2*D(:,:,i)*C_bar(:,i) - 2*D(:,:,i)'*D(:,:,i)*xdp2(:,i));
        
        %Computing N_{Ginv*d/dt(dL/dxd)}
        N_Ginv_d_dt_dL_dxd(:,i) = 2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*...
                                (D_dot(:,:,i)*D(:,:,i)*xdp2(:,i) + D_dot(:,:,i)*C_bar(:,i) + ...
                                D(:,:,i)'*D_dot(:,:,i)*xdp2(:,i) + D(:,:,i)'*D(:,:,i)*xddp2(:,i) + D(:,:,i)'*Cbar_dot(:,i));
    
        Ginv_dL_dxd(:,i) = [(xd(1:NB,i)-x(NB+1:2*NB,i)); xd(NB+1:2*NB,i) + dFD_dtau(:,:,i)*C_bar(:,i)];

        Ginv_d_dt_dL_dxd(:,i) = [2*(xdd(1:NB,i)-xd(NB+1:2*NB,i)); N_Ginv_d_dt_dL_dxd(:,i)];

        Fd = [x(NB+1:2*NB,i); -dFD_dtau(:,:,i)*C_bar(:,i)];

        L = (xd(:,i)-Fd)'*G*(xd(:,i)-Fd);

        N(:,i) = [2*(xdd(1:NB,i)-xd(NB+1:2*NB,i)); N_Ginv_d_dt_dL_dxd(:,i) + N_p2p3p4_pino(:,i)];
        M(:,i) = k*[zeros(NB,1);2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*(xd(1:NB,i)-x(NB+1:2*NB,i))];
                                                                                  
        p1NM_barr = dbarr_dt(:,i)*Ginv_dL_dxd(:,i) + barr(:,i)*Ginv_d_dt_dL_dxd(:,i);

        p2NM_barr = G_inv*dbarr_dx(:,i)*L + barr(:,i)*(M(:,i)+[zeros(NB,1);N_p2p3p4_pino(:,i)]);
        
        NM(:,i) = p1NM_barr + p2NM_barr;

        
    end

    varargout{1} = N;
    varargout{2} = M;
    varargout{3} = N_Ginv_d_dt_dL_dxd;
    varargout{4} = N_p2p3p4_pino;
    varargout{5} = dFD_dtau;
    varargout{6} = C_bar;


end