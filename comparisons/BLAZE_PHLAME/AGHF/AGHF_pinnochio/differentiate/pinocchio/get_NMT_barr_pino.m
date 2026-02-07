function [NMT, varargout] = get_NMT_barr_pino(urdf_filename, x, xd, xdd, k, NB, jtype, Xtree, ...
    parent, I, transmissionInertia, barr_func, dbarr_dx_func, FK_info)

% NMT formulation with a barrier.
Nt = size(x, 2);
% This function that uses pinnochio to compute NM for the AGHF PDE evaluation
xp1 = x(1:NB, :);
xp2 = x(NB+1:2*NB, :);
xdp1 = xd(1:NB, :);
xdp2 = xd(NB+1:2*NB, :);
xddp2 = xdd(NB+1:end, :);

Fd_mat = zeros(2*NB, Nt);

%Compute  data
[dFD_dq,dFD_dqd,dFD_dtau,C_bar,...
    Cbar_dot, Fd_bot] = AGHF_N_terms_pinnochio_mex_NMTver(urdf_filename, xp1, xp2, xdp1, xdp2);
Fd_mat(1 : NB, :) = xp2;
Fd_mat(NB + 1 : 2 * NB, :) = Fd_bot;

[D, D_dot, dg1, dg2, dg3] = get_D_Ddot_dgs_crb_coder(NB, jtype, Xtree, parent, ...
    I, transmissionInertia, xp1, xdp1, xdp2, Fd_mat);

k_inv_diag = diag(1/k*ones(NB,1));
k_diag = diag(k*ones(NB,1));

% Allocate memory for components
N_p2p3p4_pino = zeros(2*NB, Nt);

N_Ginv_d_dt_dL_dxd = zeros(NB, Nt);
N = zeros(2*NB, Nt);
M = zeros(2*NB, Nt);
T = zeros(2*NB, Nt);
NM = zeros(2*NB,Nt);
Ginv_dL_dxd = zeros(2*NB, Nt);
Ginv_d_dt_dL_dxd = zeros(2*NB, Nt);
NMT = zeros(2*NB, Nt);
G_inv_dL_dx = zeros(2*NB, Nt);
G_inv_d_dt_dL_dxd = zeros(2 * NB, Nt);
G_inv_dL_dxd = zeros(2 * NB, Nt);
L_store = zeros(1, Nt);
G_inv_d_dt_dLprime_dxd = zeros(2 * NB, Nt);
G_inv_dLprime_dx = zeros(2*NB, Nt);

barr = zeros(1, Nt);
dbarr_dx = zeros(2*NB, Nt);
dbarr_dt = zeros(1, Nt);
G = zeros(2*NB, 2*NB, Nt);
G_inv = zeros(2*NB, 2*NB, Nt);

%if FK_info has stuff in it, use those functions to compute the FK for
%all the q's and qd's.
if ~isempty(FK_info)
    FK_n = FK_info.FK(x);
    dFK_dx_raw = FK_info.dFK_dx_reshaped(x); 
    dFK_dx_n = permute(reshape(dFK_dx_raw, 3, 2, []), [2, 1, 3]);
end

for i = 1 : Nt
    % Computing barrier function and its derivative
    if isempty(FK_info)
        continue
    else
        barr(1, i) = barr_func( FK_n(:, i) );
        % dbarr_dx(:, i) = dbarr_dx_func( FK_n(:, i), dFK_dx_n(:, :, i), barr(1, i) );
        dbarr_dx(:, i) = dbarr_dx_func( FK_n(:, i), dFK_dx_n(:, :, i) );
        dbarr_dt(1, i) = dbarr_dx( :, i ).' * xd( :, i );
    end

    %Computing G_inv and G
    G_inv(:, :, i) = blkdiag(k_inv_diag, dFD_dtau(:,:,i)*dFD_dtau(:,:,i));
    G(:, :, i) = blkdiag(k_diag, D(:,:,i)*D(:,:,i));
    
    % Computing p's
    p2_top = k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * C_bar(:, i);
    p3_top = k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * C_bar(:, i);
    p4_top = 2 .* k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * D(:, :, i) * xdp2(:, i);

    p2_bot_N =  dFD_dtau(:,:,i) * dFD_dtau(:,:,i) * (-dFD_dqd(:,:,i)).' * D(:,:,i) * C_bar(:,i);
    p3_bot_N = p2_bot_N;
    p4_bot_N = 2 * dFD_dtau(:,:,i) * dFD_dtau(:,:,i)  * (-dFD_dqd(:,:,i)).' * D(:,:,i)  * D(:, :, i) * xdp2(:,i);

    % Computing N_{p2p3p4}, this includes T
    % N_p2p3p4_pino(1 : NB) = 2 .* k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * ( C_bar(:, i) - D(:, :, i) * xdp2(:, i));
    N_p2p3p4_pino(1 : NB, i) = (p2_top + p3_top + p4_top);
    % N_p2p3p4_pino(NB + 1 : 2 * NB,i) = dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*(-dFD_dqd(:,:,i))'*(2*D(:,:,i)*C_bar(:,i) + 2*D(:,:,i)'*D(:,:,i)*xdp2(:,i));
    N_p2p3p4_pino(NB + 1 : 2 * NB,i) = 2.*p2_bot_N  + p4_bot_N;

    % Computing N_{Ginv*d/dt(dL/dxd)}
    N_Ginv_d_dt_dL_dxd(:, i) = 2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*...
                            (D_dot(:,:,i)*D(:,:,i)*xdp2(:,i) + D_dot(:,:,i)*C_bar(:,i) + ...
                            D(:,:,i)'*D_dot(:,:,i)*xdp2(:,i) + D(:,:,i)'*D(:,:,i)*xddp2(:,i) + D(:,:,i)'*Cbar_dot(:,i));

    % Computing NM
    N(:,i) = [ 2*(xdd(1:NB,i)-xd(NB+1:2*NB,i)); N_Ginv_d_dt_dL_dxd(:,i) ] - N_p2p3p4_pino(:, i);

    % is M missing a sign?
    M(:,i) = k * [zeros(NB,1); 2 * dFD_dtau(:,:,i) * dFD_dtau(:,:,i) * (xd(1:NB,i) - x(NB+1:2*NB,i)) ];

    % Computing T: only comes from G_inv * (dg1 + dg2 + dg3)
    % dg1_pre, dg2_pre, dg3_pre
    T(:, i) = -G_inv(:, :, i) * ( dg1(:, i) + dg2(:, i) + dg3(:, i) ); % +dg3 because I computed dg3 with the sign already

    % Computing G_inv_dL_dx
    G_inv_dL_dx(:, i) = N_p2p3p4_pino(:, i) - T(:, i) - M(:, i);
    G_inv_d_dt_dL_dxd(:, i) = [ 2*(xdd(1:NB,i)-xd(NB+1:2*NB,i)); N_Ginv_d_dt_dL_dxd(:,i) ];
    Fd = [x( NB + 1 : 2 * NB, i); -dFD_dtau(:,:,i)*C_bar(:,i)];
    L = (xd(:,i)-Fd)'*G(:, :, i)*(xd(:,i)-Fd);
    L_store(1, i) = L;
    G_inv_dL_dxd(:, i) = 2 .* (xd(:,i) - Fd );

    % NMT(:, i) = G_inv_d_dt_dL_dxd - G_inv_dL_dx; % this would be correct without a barrier
    % barr
    % dbarr_dx
    % dbarr_dt



    G_inv_dLprime_dx(:, i) = G_inv(:, :, i) * dbarr_dx(:, i) * L + barr(1, i) * G_inv_dL_dx(:, i);
    G_inv_d_dt_dLprime_dxd(:, i) = dbarr_dt(:, i) * G_inv_dL_dxd(:, i) + barr(1, i) * G_inv_d_dt_dL_dxd(:, i);
    NMT(:, i) = G_inv_d_dt_dLprime_dxd(:, i) - G_inv_dLprime_dx(:, i);

end

varargout{1} = G_inv_d_dt_dLprime_dxd;
varargout{2} = G_inv_dLprime_dx;
varargout{3} = G;
varargout{4} = barr;
varargout{5} = L_store;
varargout{6} = G_inv_dL_dx;
varargout{7} = dbarr_dx;
varargout{8} = G_inv;
varargout{9} = dbarr_dt;

varargout{10} = G_inv_dL_dxd;
varargout{11} = G_inv_d_dt_dL_dxd;
end










