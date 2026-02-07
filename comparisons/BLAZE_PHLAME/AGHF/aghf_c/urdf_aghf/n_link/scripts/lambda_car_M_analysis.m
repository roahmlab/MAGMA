clear; clc; close all;
% Implemented for the unicycle

%% PDEPE

X0 = [0 0 0 0 0]'; %initial value
Xf = [0 -1 0 0 0]'; %final value
T = 1; %total time
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 1000; % max value of s
t = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 50000;

opts = odeset('AbsTol',1e-4);
m = 0;

%solve the PDE with matlab's PDEPE
tic
sol = pdepe(m,@(t,s,x,DxDt) pdefunc_unicycle_5_2_GHF(t,s,x,DxDt,k),...
    @(t) mypdexic_unicycle_5_2_input(t,X0,Xf,T),...
    @(xl,ul,xr,ur,s) mypdexbc_unicycle_5_2_input(xl,ul,xr,ur,s,X0,Xf),...
    t,s,opts);
toc

% Extract out PDE solutions

[x, dx]=pdeval(m,t,sol(end,:,1),t);
[y, dy]=pdeval(m,t,sol(end,:,2),t);
[th, dth]=pdeval(m,t,sol(end,:,3),t);
[u1,du1]=pdeval(m,t,sol(end,:,4),t);
[u2,du2]=pdeval(m,t,sol(end,:,5),t);

% extract controls and euler integrate dynamics
X = zeros(5,N);
X(:,1) = X0;
for i =1: (N-1)
    X(:,i+1) = X(:,i) + ([X(4,i)*cos(X(3,i)) X(4,i)*sin(X(3,i)) X(5,i) du1(i) du2(i)].') *(t(i+1)-t(i)); % dynamics
end

%% Plot pde solution vs forward simulated
figure(1);
plot(t, x); hold on
plot(t, X(1, :));
legend('pde solution', 'fwd simulated');
title('PDEPE: x1')

figure(2);
plot(t, y); hold on
plot(t, X(2, :));
legend('pde solution', 'fwd simulated');
title('PDEPE: x2')


figure(3);
plot(t, th); hold on
plot(t, X(3, :));
legend('pde solution', 'fwd simulated');
title('PDEPE: x3')

%% Get all solutions along the way
Y_sol_cont = cell(Ns, 1);
for ii = 1 : Ns
    x = sol(ii, :, 1);
    y = sol(ii, :, 2);
    th = sol(ii, :, 3);
    u1 = sol(ii, :, 4);
    u2  = sol(ii, :, 5);
    Y_sol_cont{ii, 1} = [x; y; th; u1; u2];
end

%% Lambda method
nx = 3;
nu = 2;
% symbols
xi_s = sym('x_ini', [nx, 1], 'real');
xf_s = sym('x_fin', [nx, 1], 'real');
ui_s = sym('u_ini', [nu, 1], 'real');
uf_s = sym('u_fin', [nu, 1], 'real');
syms k 'real'; % lambda
syms h 'real'; % delta t
y_matrix = sym('y_mat', [nx + nu, N - 2], 'real'); % 1st and last are BCs
Y0_s = [xi_s; ui_s];
Yf_s = [xf_s; uf_s];
y_matrix = [Y0_s, y_matrix, Yf_s];
y_matrix_unk = y_matrix(:, 2 : end - 1);

% construct the main matrix of nonlinear algebraic equations
dy_ds_matrix = sym(zeros([nx + nu, N]));
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("ii: %d \n", ii);
    y_curr = y_matrix(:, ii);
    y_plus = y_matrix(:, ii + 1);
    y_minus = y_matrix(:, ii - 1);

    f_plus_half = f_vec( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h));
    
    f_minus_half = f_vec( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h));

    A_plus_half = A_vec( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h), k);
    
    A_minus_half = A_vec( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h), k);

    num_p1 = f_plus_half - f_minus_half;
    num_p2 = (A_plus_half + A_minus_half) * (h / 2);
    dy_ds_matrix(:, ii) = (num_p1 + num_p2) / h;
end

%% get the vector of algebraic equations
y_vec_aligned = y_matrix(:, 2 : end - 1);
y_vec_aligned = y_vec_aligned(:); % ordered by time in ascending order
y0_s_aligned = Y0_s(:);
yf_s_aligned = Yf_s(:);
Z = []; % not sure of the shape
Z_lambda = [];
Z_not_lambda = [];
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("ii: %d \n", ii);
    for jj = 1 : (nx + nu)
        % iterate through the equations
        part = dy_ds_matrix(jj, ii);
        p_lambda = jacobian(part, k);
        % p_not_lambda = simplify(part - k * p_lambda);
        % Z = [Z; p_lambda; p_not_lambda];
        Z_lambda = [Z_lambda; p_lambda];
        % Z_not_lambda = [Z_not_lambda; p_not_lambda];
    end
end

%% replacing symbols by values
vec_symbolics = [h; y0_s_aligned; yf_s_aligned];
h_num = T / (N - 1);
Z_lambda_num = subs(Z_lambda, vec_symbolics, [h_num; X0; Xf]);
% Z_lambda_num = double(subs(Z_lambda_num, y_matrix(:), Y_sol(:)));

%% DOING IT FOR ALL THE s values along the homotopy of pdepe
M_norm = [];
N_norm = [];
for ii = 1 : Ns
    fprintf("deformation ii : %d \n", ii)
    curr_y_sol = Y_sol_cont{ii};
    Z_lambda_num_curr = double(subs(Z_lambda_num, y_matrix(:), curr_y_sol(:)));
    M_norm = [M_norm; norm(Z_lambda_num_curr)];
end

%%
%%
figure(10);
plot(s, M_norm)
ylabel('norm of M');
xlabel('s value');
grid on;

figure(11);
plot(s(2 : end), M_norm(2:end))
ylabel('norm of M');
xlabel('s value');
set(gca, 'YScale', 'log')
grid on;

%% Functions
function [res] = f_vec(x, DxDt)
    dqx = DxDt(1);
    dqy = DxDt(2);
    dth = DxDt(3);
    du1 = DxDt(4);
    du2 = DxDt(5);
    
    qx = x(1);
    qy = x(2);
    th = x(3);
    u1 = x(4);
    u2 = x(5);
    %G_inv * dL/d_xd
    res = [(dqx - u1*cos(th));
        (dqy - u1*sin(th));
                (dth - u2);
                         du1;
                         du2]; 
end

function [res] = A_vec(x, DxDt, k)
    dqx = DxDt(1);
    dqy = DxDt(2);
    dth = DxDt(3);
    du1 = DxDt(4);
    du2 = DxDt(5);
    
    qx = x(1);
    qy = x(2);
    th = x(3);
    u1 = x(4);
    u2 = x(5);
    % - G_inv * dL/dx
    res = -[0;
         0;
        u1*sin(th)*(dqx - u1*cos(th)) - u1*cos(th)*(dqy - u1*sin(th));
        - k*cos(th)*(dqx - u1*cos(th)) - k*sin(th)*(dqy - u1*sin(th));
        -(k*(2*dth - 2*u2))/2];
end

function f_plus_half = get_f_plus_half(f_plus, f_curr)
    % assumes constant delta t
    f_plus_half = f_curr + (f_plus - f_curr) / 2;
end

function f_minus_half = get_f_minus_half(f_minus, f_curr)
    f_minus_half = f_minus + (f_curr - f_minus) / 2;
end

function df_dt = get_derivative_plus_half(f_plus, f_curr, h)
    % dy(i+1/2, s) /dt
    df_dt = (f_plus - f_curr) / h;
end

function df_dt = get_derivative_minus_half(f_curr, f_minus, h)
% dy(i-1/2, s) / dt
    df_dt = (f_curr - f_minus) / h;
end
















