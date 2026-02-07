% This script computes the jacobian of the AGHF symbolically

% clc;
% clear all;
close all;

addpath(genpath('../AGHF_pinnochio/differentiate/pinocchio'));
addpath(genpath('../AGHF_pinnochio'));
addpath("cheb_helper_functions/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio');
addpath('../k_hole/matlab/common/')

%initialize number of bodies (2 for 2link Pendulum)
NB = 2;
num_tests = 2;

% Specify the number of pseudospectral nodes
N = 5;

%% Verify that the symbolic NMT matches pinnochio NMT

%setup random test cases
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_k = 1e5;
NMT_sym = zeros(2*NB, num_tests);

for ii = 1 : num_tests
    res = double_pend_NMT(test_k, test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii));
    NMT_sym(:, ii) = res;
end


%% Setup pinnochio model params
urdf_fn = 'dpend_v6.urdf';

% make sure this is global path
urdf_fn = which(urdf_fn);
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_fn);
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Compute pinnochio NMT and compare to symbolic NMT
NMT_pino = get_NMT_pino(urdf_fn, test_X, test_Xd, test_Xdd, test_k, NB, jtype, Xtree, parent, I, transmissionInertia);

err = abs(NMT_pino-NMT_sym);
if max(err) > 1e-5
    warning('NMT symbolic does not match NMT pino')
end

%% Set up ps values

init_ps = sym('ps',[NB*(N-1),1],'real');
init_dps = sym('dps',[NB*(N-1),1],'real');
x0  = sym('x0',[2*NB, 1],'real');
xf  = sym('xf',[2*NB, 1],'real');
init_aps = [init_ps; init_dps];
aps_mat = reshape( init_aps, N-1, NB * 2 );
full_aps_mat = [xf';aps_mat;x0'];
full_aps_vec = [xf;init_aps;x0];
aps_reshape_vec = full_aps_vec(2*NB+1 : end-2*NB)
% full_aps(1, :)

% Get D matrices
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

d_aps = D*full_aps_mat;
dd_aps = D2*full_aps_mat;

%% Compute symbolic NMT
sym_k = sym('k');
NMT_stack_sym = sym(zeros(size(full_aps_mat))).';
for ii = 1 : N+1
    res = double_pend_NMT(sym_k, full_aps_mat(ii, :)', d_aps(ii, :)', dd_aps(ii, :)');
    NMT_stack_sym(:, ii) = res;
end

NMT_stack_sym = NMT_stack_sym.';
NMT_stack_helper = [ NMT_stack_sym(2:end-1,:) ];

f = NMT_stack_helper(:);

%% Build jacobian
df_dy = sym(zeros(length(f),length(aps_reshape_vec))); 

for i = 1:length(f)
    df_dy(i,:) = jacobian(f(i),aps_reshape_vec);
end
% tic
% df_dy = simplify(df_dy);
% toc
% col_NMT_stack_sym = NMT_stack_sym

%% make jacobian function
% sym_stack = 

x0_test = rand(length(x0),1);
xf_test = rand(length(xf),1);
f_func = matlabFunction(f,'vars',{full_aps_vec});
jac_fun = matlabFunction(df_dy,'vars',{full_aps_vec});

%% Verify jacobian

test_data = load("NMT_double_pendulum_pino/y_from_ode.mat");
opts = optimoptions("fmincon",FiniteDifferenceType="central");
% ps_test = rand(length(aps_reshape_vec), 1);
% ps_test = [16.55;-0.62;0.626;-16.55;-63.88;3.56;3.56;-63.88;4649079.87;-1310225.99;1801735.09;...
%     -3498111.13;-23546152.26;7364107.02;-9084418.41;19517369.31];
% ps_test = [0.94248; 0.31419; -0.31479; -0.94238; pi/2; pi/2; pi/2; pi/2;...
%     0; 0; 0; 0; 0; 0; 0; 0];
ps_test = test_data.y;
[valid,err] = checkGradients(@(x) RHS_and_grad(x,NB,f_func,jac_fun),ps_test,opts, Display="on", Tolerance=1e-06);

% epsilon = 1e-6;
% jac_num = numerical_jacobian_aps(f_func, ps_test, epsilon,x0_test,xf_test);
% jac_sym = jac_fun([xf_test;ps_test;x0_test]);
% max_relative_difference(jac_num, jac_sym)

%% Save jacobian
% cd NMT_double_pendulum_pino
filename = strcat('jac_aps_matfile_N_',num2str(N));
save('filename','jac_fun')
% jac_fun2 = matlabFunction(df_dy,'file', filename,'vars',{aps_reshape_vec,x0,xf});

function [fval, Jval] = RHS_and_grad(x,NB,f_func,jac_fun)
    % x0_test = max(0.1*ones,3*rand(2*NB,1));
    % xf_test = max(0.1*ones,3*rand(2*NB,1));
    % x0_test = [-0.243;0.1;0;0.1];
    % xf_test = [0.2;0;0.3;-0.1];
    % x0_test = [-pi/2;0.1;0;0.1];
    % xf_test = [pi/2;0;0.3;-0.1];
    x0_test = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
    xf_test = [ pi/2; 0.0; 0; 0];

    fullaps_stack = [xf_test;x;x0_test];
    fval = f_func(fullaps_stack);

    if nargout > 1
        Jval = jac_fun(fullaps_stack);
        % Jval = jac_aps_N_5(x,x0_test,xf_test);
    end

end



