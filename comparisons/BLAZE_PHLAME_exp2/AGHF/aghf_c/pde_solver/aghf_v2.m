clear; clc; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

% trying aghf for the single pendulum

% aghf parameters
NB = 1;
Nact = 1;
T = 1.0;
u_ini = [-pi/2; 0; 0];
u_fin = [0; 0; 0]; 
% Y0 = zeros(2*NB + Nact, 1);
% Yf = zeros(2*NB + Nact, 1);

smax = 100;
lambda = 50000;
tol_pde_method = 1e-2;
mass = 1;
l = 1;
folder_sym = 'sym_generated';
mass_fn = 'D_1link_Ac_sg';
cor_fn = 'C_1link_Ac_sg';   
gravity_fn = 'G_1link_Ac_sg';
partial_lagr_fn = 'dL_dy_1link_arm_sg';

% initial condition
% for discretizing space
Nx = 200; 
X_ini = 0.0;
X_fin = T;
x_grid = linspace(X_ini, X_fin, Nx);
n_states = 3;

u0 = zeros(Nx, n_states);
u0(:, 1) = u_ini(1) + (x_grid / X_fin) * (u_fin(1) - u_ini(1));
u0(:, 2) = u_ini(2) + (x_grid / X_fin) * (u_fin(2) - u_ini(2));
% u0(:, 3) = u_ini(3) + (x_grid / X_fin) * (u_fin(3) - u_ini(3)); % might need sine
u0(:, 3) = u_ini(3) + sin(pi * (x_grid / X_fin));
% xt_0(3) = X0(3) + sin(pi*(t/T));

% independent variables for ode integration
Nt = 200;
t0 = 0.0;
tf = smax;
% tout = linspace(t0, tf, Nt);% might be better to use logspace
tout = [t0, logspace(-4, log10(smax), Nt-1)];
% [0 logspace(-4,log10(smax),Ns-1)];

nout = Nt;

% create the aghf object so we can use its functions
aghf = aghf_method(NB, Nact, T, u_ini, u_fin, Nx, Nt, smax, lambda, tol_pde_method, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn)


% ode integration
options = odeset('AbsTol', tol_pde_method);



% G_inv = diag(1 / [k*ones(n_states-1, 1); 1]);
G_inv = diag(1 ./ [lambda lambda 1]);

%%
% f_plot = makefuns_plot();
% 
res = aghf.get_res("symbolic");
% [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = f_plot.get_result_Y(res);
% [t, X_ode] = aghf.get_fwd_dyn("symbolic", Y_sol);
% f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
% f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);

%%
pde_handle = @(t, u) pde_aghf(t, u, n_states, Nx, G_inv, aghf, x_grid, u_ini, u_fin);
[t, u] = ode15s(pde_handle, tout, u0, options);
% [t, u] = ode45(pde_handle, tout, u0, options);


%% modify @pde_aghf to be a lambda
% add extra arguments to the ode 

function dudt = pde_aghf(t, u, n_states, Nx, G_inv, aghf, x_grid, u_ini, u_fin)
    fprintf("time : %f \n", t);
    % Nx: number of space discretizations
    dudt = zeros(Nx, n_states);
    u = reshape(u, Nx, n_states);

    % k = 50000;
    % G_inv = diag(1 / [k k 1]);
    for ii = 1 : Nx
        if (ii == 1) || (ii == Nx)
            dudt(ii, :) = zeros(1, n_states);
        else
            u_curr = u(ii, :)';
            u_prev = u(ii - 1, :)';
            delta_x_curr = x_grid(ii) - x_grid(ii-1);
            if (ii == 2)
                u_prev = u_ini;
                du_dx_curr = (u_curr - u_prev) / delta_x_curr;
                dL_du_prev = aghf.get_pL_py_symbolic_wrapped(u_prev, du_dx_curr);
            elseif (ii == 3)
                delta_x_prev = x_grid(ii-1) - x_grid(ii-2);
                u_prev_prev = u_ini;
                du_dx_curr = (u_curr - u_prev) / delta_x_curr; % finite difference
                du_dx_prev = (u_prev - u_prev_prev) / delta_x_prev;
                dL_du_prev = aghf.get_pL_py_symbolic_wrapped(u_prev, du_dx_prev);
            elseif (ii == (Nx - 1) )
                delta_x_prev = x_grid(ii-1) - x_grid(ii-2);
                u_prev_prev = u(ii - 2, :)';
                du_dx_curr = (u_fin - u_curr) / delta_x_curr;
                du_dx_prev = (u_prev - u_prev_prev) / delta_x_prev;
                dL_du_prev = aghf.get_pL_py_symbolic_wrapped(u_prev, du_dx_prev);
            else
                delta_x_prev = x_grid(ii-1) - x_grid(ii-2);
                u_prev_prev = u(ii - 2, :)';
                du_dx_curr = (u_curr - u_prev) / delta_x_curr; % finite difference
                du_dx_prev = (u_prev - u_prev_prev) / delta_x_prev;
                dL_du_prev = aghf.get_pL_py_symbolic_wrapped(u_prev, du_dx_prev);
            end
            dL_du_curr = aghf.get_pL_py_symbolic_wrapped(u_curr, du_dx_curr);
            Fd = aghf.get_Fd_symbolic(u_curr);
            du_dt = G_inv * (dL_du_curr - dL_du_prev) / delta_x_curr - du_dx_curr + Fd;
            dudt(ii, :) =  du_dt';
        end
    end
    dudt = dudt(:);
end

% helper function
function xt_0 = pde_ic(t, X0, Xf, T)
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
end
