% we verify the NMT with analytical(computed with pinocchio)
% versus the same but obtained symbolically.
% we will do these verifications using the double pendulum
%This is all on the path twoards getting the jacobian of NMT

close all;
clc;

%% run this file from the directory the file is stored in
addpath(genpath('../../new_pseudo_spectral/matlab/'));
addpath('../../../pseudo_spectral/NMT_double_pendulum_pino');
addpath(genpath('../..'))
addpath('../../../aghf_c/urdf_aghf/urdf')
import aghf.sym_generated.*
addpath('../../../spectral/verify_N_pinnochio')
%% Parameters
n_obstacles = 1;
% choose Nt random configurations
Nt = 1;


%% Pick urdf
% urdf_filename = 'dpend_v6.urdf'; 
urdf_filename = 'dpend_v6_revoluteEE.urdf';%% Need version with end effector as a revolute joint for fair FK comparison
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
NB = model.NB; %number of bodies used for pinnochio comparison
NB2 = 2; %number of bodies used for symbolic comparison
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0},1,NB);

%% Functions related to the barrier function

% Functions for the end effector
FK_func = @(x) [-(cos(x(1,:)) + cos(x(1,:)+x(2,:)));
                0 * x(1,:);
                sin(x(1,:)) + sin(x(1,:)+x(2,:))
                ];

% here x = [q1 q2]
dFK_dx_func = @(x) [ sin(x(2,:) + x(1,:)) + sin(x(1,:)), 0, cos(x(2,:) + x(1,:)) + cos(x(1,:)); 
                     sin(x(2,:) + x(1,:)), 0, cos(x(2,:) + x(1,:))];



% functions for the first joint(the base that is static)
FK_base_func = @(x) [ 0 * x(1,:);  0 * x(1,:);  0 * x(1,:)];
dFK_dx_base = @(x) [0* x(1,:), 0 * x(1,:), 0;
                    0*x(1,:), 0 * x(1,:), 0];

% functions for the second joint(connecting first and second link)
FK_second_func = @(x) [-cos(x(1,:)) ;
                        0 * x(1,:);
                        sin(x(1,:))
                        ];
dFK_dx_second = @(x) [
    sin(x(1, :)), 0, cos(x(1, :));
    0, 0, 0
    ];



%% make sure the distance aligns to c++
% vpa( norm(FK_base_func(x) - obstacle_position(1:3) )^2 )
% vpa( norm(FK_second_func(x) - obstacle_position(1:3) )^2 )
% vpa( norm(FK_func(x) - obstacle_position(1:3) )^2 )

%% Now we compute NMT_barr symbolically, designed for a single point in time
m_v = 1;
l_v = 1;

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
obs_mat_s = sym('obs_mat_s', [4, n_obstacles], 'real');
syms k_s real;
syms t real;
syms tau_s real;

% % Block to generate time derivatives of f(x(t)) symbolically
% X_t = sym(zeros(2 * NB, 1));
% Xd_t = sym(zeros(2 * NB, 1));
% Xdd_t = sym(zeros(2 * NB, 1));
% % Make the symbols functions of time
% for ii = 1 : 2 * NB
%     X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
%     Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
%     Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
% end
% assumeAlso(X_t, 'real')
% assumeAlso(Xd_t, 'real')
% assumeAlso(Xdd_t, 'real')
% 
% % diff_vars contains symbolic variables that will be
% % produced when we differentiate pL_pxd by time
% diff_vars = [];
% for ii = 1 : 2 * NB
%     diff_vars = [diff_vars; diff(X_t(ii), t)];
% end
% for ii = 1 : 2 * NB
%     diff_vars = [diff_vars; diff(Xd_t(ii), t)];
% end
% diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];
% 
% % new_vars containts variables that will be used
% % to replace diff_vars. For example, diff(x1(t), t)
% % will be replaced by xd(1)
% new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];

% G_diag = blkdiag(diag(k_s*ones(NB,1)),diag(ones(NB,1)));
% 
% D_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
% Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
% g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);
% 
% D_s = D_func(x_s(1:NB));
% Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
% g_s = g_func(x_s(1:NB));
% C_s = Ce_s * x_s(NB+1:2*NB) + g_s;
% 
% Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);
% F_bar_inv = blkdiag(eye(NB), D_s);
% G = F_bar_inv' * G_diag * F_bar_inv;
% L = (xd_s-Fd).'*G*(xd_s-Fd);
% G_inv = inv(G);

% % Get symbolic things related to the obstacles for
% multi_obstacle_barr_func_sym = generate_multi_obstacle_barr_func(@single_obs_barr_func, ...
%     obs_mat_s, tau_s);

% add fk for all joints
fk_base_sym = FK_base_func(x_s(1:NB2, :));
fk_second_joint_sym = FK_second_func(x_s(1:NB2, :));

fk_end_eff_value_sym = FK_func(x_s(1:NB2, :))

%% Start computing the jacobian and hessian and compare to pinnochio

%Compute Jacobian
dFK_dx = jacobian(fk_end_eff_value_sym, x_s(1:NB2))
d2FK_dx2 = sym(zeros([3,NB2,NB2]));

%Compute Hessian
for i = 1:length(x_s(1:NB2))
    d2FK_dx2(:,:,i) = diff(dFK_dx, x_s(i));
end

d2FK_dx2


%% Define x'es used to test 
x = rand(2*NB, Nt);
xd = rand(2*NB, Nt);
xdd = rand(2*NB, Nt);

xp1 = x(1:NB, :);
xp2 = x(NB+1:2*NB, :);
xdp1 = xd(1:NB, :);
xdp2 = xd(NB+1:2*NB, :);
xddp1 = xdd(1:NB, :);
xddp2 = xdd(NB+1:2*NB, :);

k_num = 1e4;
k_cons = k_num;
c_cons = 20;

obs_mat_values = zeros(4, n_obstacles);
x_max = 100 * ones(2*NB,1);
x_min = -100 * ones(2*NB,1);


%% Call pinnochio C++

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

[d2FK_dx2_pino] = AGHF_test_jacobian_barrier(urdf_filename, k_num, j_type_val,  xp1.',  xp2.',  xdp1.', xdp2.', xddp1.', xddp2.', k_cons, ...
    c_cons,  obs_mat_values,  x_max,  x_min);


%% Compute the same values using analytical FK
idx = 1;
d2FK_dx2_ana = double(subs(d2FK_dx2,x_s,x(:,idx)))