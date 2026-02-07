% we verify the NMT with barrier formulation analytical(computed with pinocchio)
% versus the same but obtained symbolically.
% we will do these verifications using the double pendulum

close all; clear; clc;

rng(13);

addpath('../../../aghf_c/urdf_aghf/n_link/sym_generated')
addpath('../../../aghf_c/urdf_aghf/urdf')
addpath('../../../spectral/verify_N_pinnochio')
addpath(genpath('../../../new_spectral/'))
addpath('/home/cesarramos/repos/AGHF/symbolic_math_AGHF')
import aghf.sym_generated.*
urdf_filename = 'dpend_v6.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% choose Nt random configurations
Nt = 1;

% for the metric
% k_num = 10000;
k_num = 16804.07916994441;
tau = 0.01;

% x = [1.5708;0;0;0];
% xd = [6.3246;-25.1327;0;0];
% xdd = [44.8876;-226.1947;0;0];

x = [0.26924429; 0.30374111; 0.16027289; 0.03829841];
xd = [ 0.12948467; 0.1647543; 0.2926743; 0.11969669];
xdd = [0.88656627; 0.49368614; 0.27512919; 0.69490207];
% x = [1.57, 1; 0, 0; 0, 0; 0, 0];
% xd = rand(2*model.NB, Nt);
% xdd = rand(2*model.NB, Nt);


% Related to barrier function (this generates for a single obstacle)
% x_max = rand(2*model.NB, Nt); % not sure where this is being used

% obs_vals = rand(2*model.NB, Nt);
% We assume that the obstacles are statics
% obs_mat_values: (3 + 1) x (N_obstacles)
% each column : first 3 values are the position of the obstacle and the 4th value 
%     is the radius of it
% obs_mat_values = [
%     0.75; 0; 0; 0.5
% ];

n_obstacles = 1;
% obs_mat_values = [
%    0; 2; 0.0; 0.5;
% ];
obs_mat_values = [
   0.05054609; 0.0; 0.25884733; 0.88599644
];

% n_obstacles = 2;
% obs_mat_values = [
%     0, 1e5;
%     2, 1e5;
%     0, 0;
%     0.5, 0.5;
%     ];

%extract model info to pass to get_N
NB = model.NB;
jtype = model.jtype;
Xtree = model.Xtree;
parent = model.parent;
I = model.I;
transmissionInertia = repmat({0}, 1, NB);

% building barrier function stuff(note, this was designed for a single obstacle)
% FK_func = @(x) [cos(x(1,:)) + cos(x(1,:)+x(2,:));
%         sin(x(1,:)) + sin(x(1,:)+x(2,:)); 
%         0 * x(1,:)];
FK_func = @(x) [-(cos(x(1,:)) + cos(x(1,:)+x(2,:)));
                sin(x(1,:)) + sin(x(1,:)+x(2,:)); 
                0 * x(1,:)];

dFK_dx_func = @(x) [- sin(x(2,:) + x(1,:)) - sin(x(1,:)), cos(x(2,:) + x(1,:)) + cos(x(1,:)), 0; 
            -sin(x(2,:) + x(1,:)), cos(x(2,:) + x(1,:)), 0];

dFK_dx_func_reshaped = @(x) [...
    - sin(x(2,:) + x(1,:)) - sin(x(1,:)); ...
    cos(x(2,:) + x(1,:)) + cos(x(1,:)); ...
     0*x(2,:); 
    -sin(x(2,:) + x(1,:));  ...
    cos(x(2,:) + x(1,:)); ...
   0*x(2,:)
    ];

% barr_func = @(FK_n) 1 + exp((obs_vals(3).^2 - ((obs_vals(1:2)-FK_n).'*(obs_vals(1:2)-FK_n)) )/tau);
% dbarr_dx_func = @(FK_n,dFK_dx,barr) [2/tau*dFK_dx*((obs_vals(1:2)-FK_n))*(barr-1);zeros(NB,1)];

barr_func = generate_multi_obstacle_barr_func(@single_obs_barr_func, obs_mat_values, tau);
dbarr_dx_func = generate_multi_obstacle_dbarr_dx_func(@single_dbarr_dx_func, obs_mat_values, tau, NB);

FK_info.FK = FK_func;
FK_info.dFK_dx = dFK_dx_func;
FK_info.dFK_dx_reshaped = dFK_dx_func_reshaped;

% Values of the barrier for these obstacles
% FK_n = FK_func(x);
% dFK_dx_n = dFK_dx_func(x);
% dFK_dx_reshaped_n = dFK_dx_func_reshaped(x);

[NMT_barr, G_inv_d_dt_dLprime_dxd, G_inv_dLprime_dx, G_ana,...
    barr_ana, ...
    L_ana, ...
    G_inv_dL_dx_ana, ...
    dbarr_dx_ana, ...
    G_inv_ana, ...
    dbarr_dt_ana, ...
    G_inv_dL_dxd_ana,...
    G_inv_d_dt_dL_dxd_ana] = ...
    get_NMT_barr_pino(urdf_filename, x, xd, xdd, k_num, NB, jtype, Xtree, ...
        parent, I, transmissionInertia, barr_func, dbarr_dx_func, FK_info);

%% validate
fk_value = FK_func(x);
radius = obs_mat_values(4);
obstacle_position = obs_mat_values(1 : 3);
single_obs_barr_func(fk_value, radius, tau, obstacle_position)
single_obs_barr_func(zeros(3, 1), radius, tau, obstacle_position);
FK_second_func = @(x) [-cos(x(1,:)) ;
                       sin(x(1,:)); 
                        0 * x(1,:)];

%% Now we compute NMT_barr symbolically, designed for a single point
m_v = 1;
l_v = 1;

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
obs_mat_s = sym('obs_mat_s', [4, n_obstacles], 'real');
syms k_s real;
syms t 'real';
syms tau_s real;

% Block to generate time derivatives of f(x(t)) symbolically
X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));
% Make the symbols functions of time
for ii = 1 : 2 * NB
    X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
    Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
    Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
end
assumeAlso(X_t, 'real')
assumeAlso(Xd_t, 'real')
assumeAlso(Xdd_t, 'real')

% diff_vars contains symbolic variables that will be
% produced when we differentiate pL_pxd by time
diff_vars = [];
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(X_t(ii), t)];
end
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(Xd_t(ii), t)];
end
diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];

% new_vars containts variables that will be used
% to replace diff_vars. For example, diff(x1(t), t)
% will be replaced by xd(1)
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];

G_diag = blkdiag(diag(k_s*ones(NB,1)),diag(ones(NB,1)));

D_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

D_s = D_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);
F_bar_inv = blkdiag(eye(NB), D_s);
G = F_bar_inv' * G_diag * F_bar_inv;
L = (xd_s-Fd).'*G*(xd_s-Fd);
G_inv = inv(G);

% Get symbolic things related to the obstacles
multi_obstacle_barr_func_sym = generate_multi_obstacle_barr_func(@single_obs_barr_func, obs_mat_s, tau_s);
fk_value_sym = FK_func(x_s(1:NB, :));
dFK_dx_sym = dFK_dx_func(x_s(1:NB, :));
barr_value_s = multi_obstacle_barr_func_sym(fk_value_sym);

multi_obstacle_dbarr_dx_func_sym = generate_multi_obstacle_dbarr_dx_func(@single_dbarr_dx_func, ...
    obs_mat_s, tau_s, NB);
dbarr_dx_s = multi_obstacle_dbarr_dx_func_sym(fk_value_sym, dFK_dx_sym);

Lprime = barr_value_s * L;

% get the RHS of the PDE

% Bulding d/dt (dLprime / dxd)
pLprime_pxd = jacobian(Lprime, xd_s).';
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pLprime_pxd_f = subs(pLprime_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pLprime_pxd_f = diff(pLprime_pxd_f,t); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pLprime_barr_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars );


% Building dLprime / dx
pLprime_px = jacobian(Lprime, x_s).';

%building NMT (or the RHS of the pde)
rhs_sym = G_inv * (dt_pLprime_barr_pxd - pLprime_px);

% building other expression to help debugging
G_inv_dL_dx_sym = G_inv * jacobian(L, x_s).';
G_inv_dL_dxd_sym = G_inv * jacobian(L, xd_s).';
dbarr_dt_sym = dbarr_dx_s.' * xd_s;

% building d/dt dL /dxd
pL_pxd = jacobian(L, xd_s).';
pL_pxd_f = subs(pL_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_pxd_f = diff(pL_pxd_f, t);
dt_pL_pxd = subs( dt_pL_pxd_f, diff_vars, new_vars );
Ginv_dt_pL_pxd_sym = G_inv * dt_pL_pxd;

%% Debug symbolic expressions one by one
symbolic_values = {k_s, obs_mat_s, tau_s, x_s, xd_s, xdd_s};
for ii = 1 : size(x, 2)

    numeric_values = {k_num, obs_mat_values, tau, x(:, ii), xd(:, ii), xdd(:, ii)};
    rhs_sym_num = replace_and_eval(symbolic_values, numeric_values, rhs_sym);

    fprintf("err: sample %d:  %f \n",ii, norm(rhs_sym_num - NMT_barr(:, ii)));
end

%%
idx = Nt;
curr_num_values = {k_num, obs_mat_values, tau, x(:, idx), xd(:, idx), xdd(:, idx)};

G_inv_d_dt_dLprime_dxd_num = replace_and_eval(symbolic_values, curr_num_values, G_inv * dt_pLprime_barr_pxd);
fprintf("err: G_inv_d_dt_dLprime_dxd %f \n", norm(G_inv_d_dt_dLprime_dxd_num - G_inv_d_dt_dLprime_dxd(:, idx)));

G_inv_dLprime_dx_num = replace_and_eval(symbolic_values, curr_num_values, G_inv * pLprime_px);
fprintf("err: G_inv_dLprime_dx %f \n", norm(G_inv_dLprime_dx_num - G_inv_dLprime_dx(:, idx)));

%% debugging G_inv_dLprime_dx
G_inv_dL_dx_num = replace_and_eval(symbolic_values, curr_num_values, G_inv_dL_dx_sym);
fprintf("G_inv_dL_dx: %f \n", norm(G_inv_dL_dx_num - G_inv_dL_dx_ana(:, idx)));

L_num = replace_and_eval(symbolic_values, curr_num_values, L);
fprintf("err: L: %f\n", norm(L_ana(:, idx) - L_num))

barr_num = replace_and_eval(symbolic_values, curr_num_values, barr_value_s);
fprintf("err: barr_num :%f \n", norm(barr_num - barr_ana(idx)))

dbarr_dx_num = replace_and_eval(symbolic_values, curr_num_values, dbarr_dx_s);
fprintf("err: dbarr_dx %f \n", norm(dbarr_dx_num - dbarr_dx_ana(:, idx) ))

G_inv_num = replace_and_eval(symbolic_values, curr_num_values, G_inv);
fprintf("err: G_inv :%f\n", norm( G_inv_num - G_inv_ana(:, :, idx)))

%% debugging G_inv_d_dt_dLprime_dxd
dbarr_dt_num = replace_and_eval(symbolic_values, curr_num_values, dbarr_dt_sym);
fprintf("err: dbarr_dt: %f \n", norm(dbarr_dt_num - dbarr_dt_ana(idx)));

G_inv_dL_dxd_num = replace_and_eval(symbolic_values, curr_num_values, G_inv_dL_dxd_sym);
fprintf("err: G_inv_dL_dxd: %f \n", norm(G_inv_dL_dxd_num - G_inv_dL_dxd_ana(:, idx)));

Ginv_dt_pL_pxd_num = replace_and_eval(symbolic_values, curr_num_values, Ginv_dt_pL_pxd_sym);
fprintf("err: Ginv_dt_pL_pxd: %f \n", norm(Ginv_dt_pL_pxd_num - G_inv_d_dt_dL_dxd_ana(:, idx)));

%%

% G_inv_dL_dx_num = replace_and_eval(symbolic_values, curr_num_values, G_inv_dL_dx_sym );
% fprintf("err: G_inv_dL_dx %f \n", norm(G_inv_dL_dx_num - G_inv_dL_dx_ana(:, idx)))
% %G_inv_dL_dx_ana
% 
% G_inv_dLprime_dx_num = replace_and_eval(symbolic_values, numeric_values, G_inv * pL_px);
% fprintf("err: %f \n", norm(G_inv_d_dt_dLprime_dxd_num - G_inv_d_dt_dLprime_dxd));
% fprintf("err: %f \n", norm(G_inv_dLprime_dx_num - G_inv_dLprime_dx));
% 
% G_num = replace_and_eval(symbolic_values, numeric_values, G);
% barr_num = replace_and_eval(symbolic_values, numeric_values, barr_value_s);
% fprintf("err: %f \n", norm(G_num - G_ana))
% fprintf("err: %f \n", norm(barr_num - barr_ana))


% D_num = replace_and_eval(symbolic_values, numeric_values, D_s);
% fprintf("err: %f \n", norm(D_num - D_ana))

%% Verifying the dgs when there are multiple samples

% replace_and_eval(symbolic_values, numeric_values, barr_value_s)


%% Helper functions(will move outside soon...)
function value = replace_and_eval(symbolic_values, numeric_values, sym_expr)
    value = sym_expr;
    for ii = 1 : numel(symbolic_values)
        value = subs( value, symbolic_values{ii}, numeric_values{ii});
    end
    value = double(value);
end

% Note: the way this is constructed I am calling single_obs_barr_func twice
%   once in inner_multi_obstacle_dbarr_dx_func and again in inner_multi_obstacle_barr_func
function [multi_obstacle_dbarr_dx_func] = generate_multi_obstacle_dbarr_dx_func(single_dbarr_dx_func, obs_mat_values, tau, NB)
    n_obstacles = size(obs_mat_values, 2);

    function dbarr_dx_total = inner_multi_obstacle_dbarr_dx_func(fk_value, dFK_dx)
        dbarr_dx_total = zeros(2*NB, 1);
        for ii = 1 : n_obstacles
            obstacle_position =  obs_mat_values(1 : 3, ii);
            radius = obs_mat_values(4, ii);
            barr_val = single_obs_barr_func(fk_value, radius, tau, obstacle_position);
            dbarr_x = single_dbarr_dx_func(obstacle_position, dFK_dx, tau, fk_value, NB, barr_val);
            dbarr_dx_total = dbarr_dx_total + dbarr_x;
        end
    end
    multi_obstacle_dbarr_dx_func = @inner_multi_obstacle_dbarr_dx_func;
end

function dbarr_dx_val = single_dbarr_dx_func(obstacle_position, dFK_dx, tau, fk_value, NB, barr_value)
    % returns an ( 2*NB, 1) vector
    dif_vec = obstacle_position - fk_value;
    dbarr_dx_val = [ 2 / tau * dFK_dx * dif_vec * (barr_value-1); zeros(NB, 1)];
end

function [multi_obstacle_barr_func] = generate_multi_obstacle_barr_func(single_obs_barr_func, obs_mat_values, tau)
    % Input:
    % -----
    %   single_obs_barr_func: function : (fk_value, radius) -> barr_value
    %       fk_value: (3, 1)
    %       raidus: (1)

    % Output
    % multi_obstacle_barr_func: function : (x) -> value : maps from state of the system to value of the
    %    multiple obstacle barrier function.

    n_obstacles = size(obs_mat_values, 2);
    function barr_value_total = inner_multi_obstacle_barr_func(fk_value)
        % fk_value: (3, 1) or (2, 1) is the position of the end effector
        barr_value_total = 0;
        for ii = 1 : n_obstacles
            obstacle_position =  obs_mat_values(1 : 3, ii);
            radius = obs_mat_values(4, ii);
            barr_val = single_obs_barr_func(fk_value, radius, tau, obstacle_position);
            barr_value_total = barr_value_total + barr_val;
        end
    end
    multi_obstacle_barr_func = @inner_multi_obstacle_barr_func;

end

function [barr_val] = single_obs_barr_func(fk_value, radius, tau, obstacle_position)
    dist = obstacle_position-fk_value;
    barr_val = 1 + ...
               exp( ...
                    (radius.^2 - ( dist.' * dist ) ) / tau);
end