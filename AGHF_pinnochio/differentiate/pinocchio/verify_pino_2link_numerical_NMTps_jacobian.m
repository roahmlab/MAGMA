
%% Jacobian Details

% This script computes the jacobian of the AGHF symbolically

% clc;
% clear all;
close all;

% addpath("../pseudo_spectral/aghf_fn/");
% addpath("../pseudo_spectral/extract_controls/");
% addpath(genpath('../AGHF_comparisons/urdfs/'));
% addpath('../AGHF_pinnochio/differentiate/pinocchio');
% addpath('../k_hole/matlab/common/');
% addpath('../pseudo_spectral/NMT_single_pendulum_pino');
% addpath('../pseudo_spectral/NMT_double_pendulum_pino');

addpath(genpath('../..'))
addpath(genpath("../pseudo_spectral/cheb_helper_functions/"));
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
addpath('../../../pseudo_spectral/NMT_double_pendulum_pino');
addpath('../../../pseudo_spectral/cheb_helper_functions/');
import aghf.sym_generated.*

%% Make numerical evaluation script to verify that I get the same jacobian from C++ as Matlab

x0 = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0.0; 0; 0];


K = 1e4;
% Specify the number of pseudospectral nodes
N = 5;

%% Set up URDF stuff
urdf_filename = 'dpend_v6.urdf';
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
NB = model.NB;

jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);


%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D_diff = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2_diff = D_diff^2; %% use this to compute the second derivative

%take off parts of differentiation matrix that wont be used for jacobian
%computation
D_ps = D_diff(2:end-1,2:end-1);
D2_ps = D2_diff(2:end-1,2:end-1);

init_ps(:,1) = linspace(xf(1),x0(1),N+1);
init_ps(:,2) = linspace(xf(2),x0(2),N+1);
% init_ps(2:end-1,2) = pi/2;
init_dps(:,1) = linspace(xf(3),x0(3),N+1);
init_dps(:,2) = linspace(xf(4),x0(4),N+1);
% init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% init_dps = D * init_ps; %% computing the derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
init_aps = init_aps(:);

aps_mat = reshape( init_aps, N-1, NB * 2 );
full_aps_mat = [xf';aps_mat;x0'];
d_aps_full = D_diff*full_aps_mat;
dd_aps_full = D2_diff*full_aps_mat;
d_aps = d_aps_full(2:end-1,:);
dd_aps = dd_aps_full(2:end-1,:);

%% Take the aps mats and format them in the right way for C++ check
xp1 = aps_mat(:, 1:NB);
xp2 = aps_mat(:, NB+1:2*NB);
xdp1 = d_aps(:, 1:NB);
xdp2 = d_aps(:, NB+1:2*NB);
xddp1 = dd_aps(:, 1:NB);
xddp2 = dd_aps(:, NB+1:2*NB);

% xp1 = round(aps_mat(:, 1:NB), 4);
% xp2 = round(aps_mat(:, NB+1:2*NB), 4);
% xdp1 = round(d_aps(:, 1:NB), 4);
% xdp2 = round(d_aps(:, NB+1:2*NB), 4);
% xddp1 = round(dd_aps(:, 1:NB), 4);
% xddp2 = round(dd_aps(:, NB+1:2*NB), 4);

% idx = 1;
% xp1 = round(aps_mat(idx, 1:NB), 4);
% xp2 = round(aps_mat(idx, NB+1:2*NB), 4);
% xdp1 = round(d_aps(idx, 1:NB), 4);
% xdp2 = round(d_aps(idx, NB+1:2*NB), 4);
% xddp1 = round(dd_aps(idx, 1:NB), 4);
% xddp2 = round(dd_aps(idx, NB+1:2*NB), 4);


%% Call C++ Jacobian
j_type_val = zeros(NB,1);
for i = 1:length(jtype)
    if isequal(jtype{i},'Rx')
        jtype_num = 1;
    elseif isequal(jtype{i},'Ry')
        jtype_num = 2;
    elseif isequal(jtype{i},'Rz')
        jtype_num = 3;
    end

    j_type_val(i) = jtype_num;
end

[D_f,D_dot_f,dFD_dtau,NMT_jac_ana,...
    Cbar_dot, Fd_bot] = AGHF_test_jacobianint(urdf_filename, K, j_type_val, xp1, xp2, xdp1, xdp2,...
                                                xddp1, xddp2, D_ps, D2_ps);

%% Setup and call matlab verification script
init_aps = aps_mat(:);
jac_sym = jac_aps_N_5(init_aps,x0,xf);

jac_sym - NMT_jac_ana



% %% Set up ps values
% init_ps = sym('ps',[NB*(N-1),1],'real');
% init_dps = sym('dps',[NB*(N-1),1],'real');
% x0  = sym('x0',[2*NB, 1],'real');
% xf  = sym('xf',[2*NB, 1],'real');
% init_aps = [init_ps; init_dps];
% aps_mat = reshape( init_aps, N-1, NB * 2 )
% x_ps_shape_temp = sym('x',[1,NB * 2])
% x_ps_shape_mat = repmat(x_ps_shape_temp,N-1,1)
% x_ps_shape_vec = x_ps_shape_mat(:)
% full_aps_mat = [xf';aps_mat;x0'];
% full_aps_vec = [xf;init_aps;x0];
% aps_reshape_vec = full_aps_vec(2*NB+1 : end-2*NB)
% test_k = sym('k',[1,1]);
% % full_aps(1, :)
% 
% % Get D matrices
% chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
% D_diff = chebdiff(chebnodes,N) %% this is used to compute the first derivative
% % D = 2*ones(N+1)
% % D(1,2) = 3;
% % D(1,5) = 5;
% D2_diff = D^2; %% use this to compute the second derivative
% 
% d_aps_full = D*full_aps_mat;
% dd_aps_full = D2*full_aps_mat;
% 
% d_aps = d_aps_full(2:end-1,:);
% dd_aps = dd_aps_full(2:end-1,:);
% 
% d_aps_vec = d_aps(:);
% dd_aps_vec = dd_aps(:);
% %% Compute symbolic NMT
% 
% NMT_stack_sym = sym(zeros(size(full_aps_mat))).';
% if NB == 1
%     for ii = 1 : N+1
%         res = single_pend_NMT(test_k, full_aps_mat(ii, :)', d_aps_full(ii, :)', dd_aps_full(ii, :)');
%         NMT_stack_sym(:, ii) = res;
%     end
% elseif NB == 2
%     for ii = 1 : N+1
%         res = double_pend_NMT(test_k, full_aps_mat(ii, :)', d_aps_full(ii, :)', dd_aps_full(ii, :)');
%         NMT_stack_sym(:, ii) = res;
%     end
% end
% 
% NMT_stack_sym = NMT_stack_sym.';
% NMT_stack_helper = [ NMT_stack_sym(2:end-1,:) ];
% 
% f = NMT_stack_helper(:);
% 
% %% Build jacobian
% df_dy = sym(zeros(length(f),length(aps_reshape_vec))); 
% 
% for i = 1:length(f)
%     df_dy(i,:) = jacobian(f(i),aps_reshape_vec);
% end
% % tic
% % df_dy = simplify(df_dy);
% % toc
% % col_NMT_stack_sym = NMT_stack_sym
% 
% 
% 
% %% Testing jacobian chain rule formulation to account for ps mixing terms (untested for more than single pend)
% 
% ps_idx = 3;
% NMT_idx = 1;
% NMT_ps = NMT_stack_helper(ps_idx-1,NMT_idx);
% 
% if NB == 1
%    NMT_val = single_pend_NMT(test_k, x_s, xd_s, xdd_s);
% elseif NB == 2
%    NMT_val = double_pend_NMT(test_k, x_s, xd_s, xdd_s); 
% end
% % 
% % d_NMT_x1 = (diff(NMT_val(NMT_idx),x_s(1)))
% % d_NMT_xd1 = (diff(NMT_val(NMT_idx),xd_s(1)))
% % d_NMT_xdd1 = (diff(NMT_val(NMT_idx),xdd_s(1)))
% % 
% % d_daps_ps1 = diff(d_aps_full(ps_idx, 1),aps_reshape_vec(1))
% % d_ddaps_ps1 = diff(dd_aps_full(ps_idx, 1),aps_reshape_vec(1))
% % 
% % d_NMTps_d_ps1 = diff(NMT_ps,aps_reshape_vec(ps_idx-1))
% % 
% % d_NMTval_d_ps1 = subs(d_NMT_x1,[x_s;xd_s],[full_aps_mat(ps_idx,:)';d_aps_full(ps_idx, :)']) ...
% %     + subs(d_NMT_xd1,[x_s;xd_s],[full_aps_mat(ps_idx,:)';d_aps_full(ps_idx, :)'])*d_daps_ps1 ...
% %     + subs(d_NMT_xdd1,[x_s;xd_s],[full_aps_mat(ps_idx,:)';d_aps_full(ps_idx, :)'])*d_ddaps_ps1
% % 
% % 
% % simplify(d_NMTval_d_ps1 - d_NMTps_d_ps1)
% 
% 
% % single_pend_NMT(test_k, full_aps_mat(ii, :)', d_aps(ii, :)', dd_aps(ii, :)');
% 
% 
% %% Build jacobian in the ps_helper structure
% 
% %build symbolic variables
% NMT_jac_x = jacobian(NMT_val,x_s);
% NMT_jac_xd = jacobian(NMT_val,xd_s);
% NMT_jac_xdd = jacobian(NMT_val,xdd_s);
% 
% % jac_aps = repmat(eye(4*NB),[2,2]);
% % jac_daps = repmat(2*ones(4*NB),[2,2]);
% % jac_ddaps = repmat(24*ones(4*NB),[2,2]);
% 
% 
% jac_ps_p1 = sym(zeros(N-1,length(init_ps)));
% jac_ps_p2 = sym(zeros(N-1,length(init_dps)));
% jac_dps_p1 = sym(zeros(N-1,length(init_ps)));
% jac_dps_p2 = sym(zeros(N-1,length(init_dps)));
% jac_ddps_p1 = sym(zeros(N-1,length(init_ps)));
% jac_ddps_p2 = sym(zeros(N-1,length(init_dps)));
% 
% % jac_ps_p1 = jacobian(init_ps,init_ps)
% % jac_ps_p2 = jacobian(init_dps,init_dps)
% % jac_dps_p1 = jacobian(d_aps_vec(1:NB*(N-1)),init_ps)
% % jac_dps_p2 = jacobian(d_aps_vec((NB*(N-1) + 1):(2*NB*(N-1))),init_dps)
% % jac_ddps_p1 = jacobian(dd_aps_vec(1:NB*(N-1)),init_ps)
% % jac_ddps_p2 = jacobian(dd_aps_vec((NB*(N-1) + 1):(2*NB*(N-1))),init_dps)
% 
% midpoint = length(d_aps_vec)/2;
% d_aps_vec_p1 = d_aps_vec(1:midpoint);
% d_aps_vec_p2 = d_aps_vec(midpoint+1:2*midpoint);
% dd_aps_vec_p1 = dd_aps_vec(1:midpoint);
% dd_aps_vec_p2 = dd_aps_vec(midpoint+1:2*midpoint);
% 
% for ii = 1:NB
%     jac_ps_p1(:,(N-1)*(ii-1)+1:ii*(N-1)) = jacobian(init_ps((N-1)*(ii-1)+1:ii*(N-1)),init_ps((N-1)*(ii-1)+1:ii*(N-1)));
%     jac_ps_p2(:,(N-1)*(ii-1)+1:ii*(N-1)) = jacobian(init_dps((N-1)*(ii-1)+1:ii*(N-1)),init_dps((N-1)*(ii-1)+1:ii*(N-1)));
%     jac_dps_p1(:,(N-1)*(ii-1)+1:ii*(N-1)) = jacobian(d_aps_vec_p1((N-1)*(ii-1)+1:ii*(N-1)),init_ps((N-1)*(ii-1)+1:ii*(N-1)));
%     jac_dps_p2(:,(N-1)*(ii-1)+1:ii*(N-1)) = jacobian(d_aps_vec_p2((N-1)*(ii-1)+1:ii*(N-1)),init_dps((N-1)*(ii-1)+1:ii*(N-1)));
%     jac_ddps_p1(:,(N-1)*(ii-1)+1:ii*(N-1)) = jacobian(dd_aps_vec_p1((N-1)*(ii-1)+1:ii*(N-1)),init_ps((N-1)*(ii-1)+1:ii*(N-1)));
%     jac_ddps_p2(:,(N-1)*(ii-1)+1:ii*(N-1)) = jacobian(dd_aps_vec_p2((N-1)*(ii-1)+1:ii*(N-1)),init_dps((N-1)*(ii-1)+1:ii*(N-1)));
% 
% end
% 
% jac_aps = repmat([jac_ps_p1,jac_ps_p2],[2*NB,1]);
% jac_daps = repmat([jac_dps_p1,jac_dps_p2],[2*NB,1]);
% jac_ddaps = repmat([jac_ddps_p1,jac_ddps_p2],[2*NB,1]);
% 
% 
% % jac_daps1 = jacobian(d_aps_vec,aps_reshape_vec)
% % jac_ddaps1 = jacobian(dd_aps_vec,aps_reshape_vec)
% 
% jac_ana = sym(zeros(2*NB*(N-1)));
% 
% 
% 
% for i = 1:(2*NB*(N-1))
%     for j = 1:(2*NB*(N-1))
%         % fprintf("(%i, %i)",i,j);
%         NMT_idx = floor((i-1)/(N-1)) + 1;
%         x_idx = floor((j-1)/(N-1)) + 1;
%         ps_idx = mod(i-1,(N-1)) + 1;
%         jac_ana(i,j) = subs(NMT_jac_x(NMT_idx,x_idx),[x_s;xd_s;xdd_s],[aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)'])*jac_aps(i,j)...
%             + subs(NMT_jac_xd(NMT_idx,x_idx),[x_s;xd_s;xdd_s],[aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)'])*jac_daps(i,j) ...
%             + subs(NMT_jac_xdd(NMT_idx,x_idx),[x_s;xd_s;xdd_s],[aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)'])*jac_ddaps(i,j) ;
%         % d_NMT_x1 = (diff(NMT_val(i),x_ps_shape_vec(j)));
%         % d_NMT_xd1 = (diff(NMT_val(i),x_ps_shape_vec(j)));
%         % d_NMT_xdd1 = (diff(NMT_val(i),x_ps_shape_vec(j)));
%     end
% end
% 
% 
% % jac_ana(5,5)
% % df_dy(5,5)
% % jac_ana(2,1)
% % df_dy(2,1)
% % jac_ana(3,1)
% % jac_ana(4,1)
% % jac_ana(5,1)
% % df_dy(5,1)
% % jac_ana(6,2)
% % df_dy(6,2)
% % f(5)
% 
% %i = 5; j = 5;
% % NMT_idx = floor((i-1)/(N-1)) + 1;
% % x_idx = floor((j-1)/(N-1)) + 1;
% % ps_idx = mod(i-1,(N-1)) + 1;
% % f(i)
% % df_dy(i,j)
% % jac_ana(i,j)
% % subs(NMT_jac_x(NMT_idx,x_idx),[x_s;xd_s;xdd_s],[aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)']);
% % subs(NMT_jac_xd(NMT_idx,x_idx),[x_s;xd_s;xdd_s],[aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)']);
% % subs(NMT_jac_xdd(NMT_idx,x_idx),[x_s;xd_s;xdd_s],[aps_mat(ps_idx,:)';d_aps(ps_idx, :)';dd_aps(ps_idx, :)'])*jac_ddaps(i,j);
% 
% %% Verify that analytical expression matches matlab symbolic
% 
% simplify(df_dy-jac_ana)
% %% See how to build jac_daps, jac_ddaps offline for any N specified