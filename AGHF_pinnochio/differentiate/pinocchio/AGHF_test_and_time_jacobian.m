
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
% addpath('../../../aghf_c/urdf_aghf/urdf')
addpath("../../../AGHF_comparisons/urdfs");
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
addpath('../../../pseudo_spectral/NMT_double_pendulum_pino');
addpath('../../../pseudo_spectral/cheb_helper_functions/');
import aghf.sym_generated.*

%% Make numerical evaluation script to veridy that I get the same jacobian from C++ as Matlab
K = 1e4;
% Specify the number of pseudospectral nodes
N = 11;

%% Set up URDF stuff
% urdf_filename = 'dpend_v6.urdf';
urdf_filename = 'kinova.urdf';
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
NB = model.NB;


%% compute the chebyshev nodes, differentiation matrix, truncated moments, 
%  and cheb poly evaluation on chebnodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D_diff = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2_diff = D_diff^2; %% use this to compute the second derivative

%% Change ps nodes and x0 and xf based on robot model

if NB == 2
    x0 = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
    xf = [ pi/2; 0.0; 0; 0];

    init_ps(:,1) = linspace(xf(1),x0(1),N+1);
    init_ps(:,2) = linspace(xf(2),x0(2),N+1);
    init_ps(2:end-1,2) = pi/2;
    init_dps(:,1) = linspace(xf(3),x0(3),N+1);
    init_dps(:,2) = linspace(xf(4),x0(4),N+1);
elseif NB == 7
    x0 = [-1.0, -1.0, -1.0, -1.0,-1.0, -1.0, -1.0,  -2.48810803, ...
  0.17484752,   5.44867024, -10.67093101, 3.74048155,  -1.46462768,...
  2.42287559].';
    xf = [-4.66060394, -2.40998571,  6.21577519,  1.68012623, ...
  5.866344  , -2.22999715, -0.14888382, -3.10241871, -0.8535074 , ...
  -6.6003043 , -1.06186214,  3.59863419, -3.54590153,  3.28717275].';

    init_ps = [];
    for ii = 1 : NB
        curr_init_x = linspace(xf(ii), x0(ii), numel(chebnodes)).';
        init_ps = [init_ps, curr_init_x];
    end

    init_dps = D_diff * init_ps; % derivative of the initial condition
end

jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);



%take off parts of differentiation matrix that wont be used for jacobian
%computation
D_ps = D_diff(2:end-1,2:end-1);
D2_ps = D2_diff(2:end-1,2:end-1);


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