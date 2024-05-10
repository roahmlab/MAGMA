function [NMT, varargout] = get_NMT_pino(urdf_filename, x, xd, xdd, k, NB, ...
    jtype, Xtree, parent, I, transmissionInertia)

%Outputs
% NMT -- N_x x N_t array of form [NMT(t1), NMT(t2), ... NMT(tf)]

%Inputs
% x -- N_x x N_t array of form [x(t1),x(t2),...x(tf)]
%   note that x(t1) = [q_{1}(t1);...;q_{N_x/2}(t1);dq_{1}(t1);...;dq_{N_x/2}(t1)]
% xd -- N_x x N_t array of form [xd(t1),xd(t2),...xd(tf)]
% xdd -- N_x x N_t array of form [xdd(t1),xdd(t2),...xdd(tf)]
% k - integer that is the AGHF penalty term
% urdf_filename - name of URDF used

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

p2_top = zeros(NB, Nt);
p3_top = zeros(NB, Nt);
p4_top = zeros(NB, Nt);
p2_bot_N = zeros(NB, Nt);
p4_bot_N = zeros(NB, Nt);
G = zeros(2*NB, 2*NB, Nt);
G_inv = zeros(2*NB, 2*NB, Nt);


for i = 1 : Nt
    %Computing G_inv and G
    G_inv(:, :, i) = blkdiag(k_inv_diag, dFD_dtau(:,:,i)*dFD_dtau(:,:,i));
    G(:, :, i) = blkdiag(k_diag, D(:,:,i)*D(:,:,i));
    
    % Computing p's
    p2_top(:, i) = k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * C_bar(:, i);
    p3_top(:, i) = k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * C_bar(:, i);
    p4_top(:, i) = 2 .* k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * D(:, :, i) * xdp2(:, i);

    p2_bot_N(:, i) =  dFD_dtau(:,:,i) * dFD_dtau(:,:,i) * (-dFD_dqd(:,:,i)).' * D(:,:,i) * C_bar(:,i);
    % p3_bot_N = p2_bot_N(:, i);
    p4_bot_N(:, i) = 2 * dFD_dtau(:,:,i) * dFD_dtau(:,:,i)  * (-dFD_dqd(:,:,i)).' * D(:,:,i)  * D(:, :, i) * xdp2(:,i);

    % Computing N_{p2p3p4}, this includes T
    % N_p2p3p4_pino(1 : NB) = 2 .* k_inv_diag * (-dFD_dq(:, :, i).') * D(:, :, i).' * ( C_bar(:, i) - D(:, :, i) * xdp2(:, i));
    N_p2p3p4_pino(1 : NB, i) = (p2_top(:, i) + p3_top(:, i) + p4_top(:, i));
    % N_p2p3p4_pino(NB + 1 : 2 * NB,i) = dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*(-dFD_dqd(:,:,i))'*(2*D(:,:,i)*C_bar(:,i) + 2*D(:,:,i)'*D(:,:,i)*xdp2(:,i));
    N_p2p3p4_pino(NB + 1 : 2 * NB,i) = 2.*p2_bot_N(:, i)  + p4_bot_N(:, i);

    % Computing N_{Ginv*d/dt(dL/dxd)}
    N_Ginv_d_dt_dL_dxd(:,i) = 2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*...
                            (D_dot(:,:,i)*D(:,:,i)*xdp2(:,i) + D_dot(:,:,i)*C_bar(:,i) + ...
                            D(:,:,i)'*D_dot(:,:,i)*xdp2(:,i) + D(:,:,i)'*D(:,:,i)*xddp2(:,i) + D(:,:,i)'*Cbar_dot(:,i));

    % Computing NM
    N(:,i) = [ 2*(xdd(1:NB,i)-xd(NB+1:2*NB,i)); N_Ginv_d_dt_dL_dxd(:,i) ] - N_p2p3p4_pino(:, i);

    % is M missing a sign?
    M(:,i) = k*[zeros(NB,1); 2*dFD_dtau(:,:,i)*dFD_dtau(:,:,i)*(xd(1:NB,i)-x(NB+1:2*NB,i))];

    % Computing T: only comes from G_inv * (dg1 + dg2 + dg3)
    % dg1_pre, dg2_pre, dg3_pre
    T(:, i) = -G_inv(:, :, i) * ( dg1(:, i) + dg2(:, i) + dg3(:, i) ); % +dg3 because I computed dg3 with the sign already

    % Computing NMT
    NMT(:, i) = N(:, i) + M(:, i)  + T(:, i);

    % Computing G_inv_dL_dx

    % this is missing M parts ??
    % temp_M = M(:, i);
    % temp_M(1 : NB, i) = 0;
    G_inv_dL_dx(:, i) = N_p2p3p4_pino(:, i) - T(:, i) - M(:, i); 



end

varargout{1} = N;
varargout{2} = M;
varargout{3} = T;
varargout{4} = N_Ginv_d_dt_dL_dxd;
varargout{5} = N_p2p3p4_pino;
varargout{6} = G_inv_dL_dx;
varargout{7} = dg1;
varargout{8} = dg2;
varargout{9} = dg3;

varargout{10} = p2_top;
varargout{11} = p3_top;
varargout{12} = p4_top;
varargout{13} = p2_bot_N;
varargout{14} = p4_bot_N;
varargout{15} = G;
varargout{16} = G_inv;
varargout{17} = D_dot;
varargout{18} = Cbar_dot;

end 































































