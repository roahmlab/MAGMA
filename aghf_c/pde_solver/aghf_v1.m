clear; clc; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

% trying aghf for the single pendulum

% aghf parameters
NB = 1;
Nact = 1;
T = 1.0;
Y0 = zeros(2*NB + Nact, 1);% shouldn't matter since we are not solving with pdpe inside aghf
Yf = zeros(2*NB + Nact, 1);% shouldn't matter since we are not solving with pdpe inside aghf
smax = 100;
lambda = 50000;
tol_pde_method = 1e-2;
% initial condition

% for discretizing space
Nx = 200; 
X_ini = 0.0;
X_fin = T;
x_grid = linspace(X_ini, X_fin, Nx);
n_states = 3;
u_ini = [-pi/2; 0; 0];
u_fin = [0.0; 0; 0];
u0 = zeros(Nx, n_states);
u0(:, 1) = u_ini + (x_grid / x_fin) * (u_fin(1) - u_ini(1));
u0(:, 2) = u_ini + (x_grid / x_fin) * (u_fin(2) - u_ini(2));
u0(:, 3) = u_ini + (x_grid / x_fin) * (u_fin(3) - u_ini(3)); % might need sine

% independent variables for ode integration
Nt = 200;
t0 = 0.0;
tf = smax;
tout = linspace(t0, tf, Nt);% might be better to use logspace
nout = Nt;

% create the aghf object so we can use its functions
aghf = aghf_method(NB, Nact, T, Y0, Yf, Nx, Nt, smax, lambda, tol_pde_method, @pde_ic);


% ode integration
reltol = 1e-4;
abstol = 1e-4;
options = odeset('RelTol', reltol, 'AbsTol', abstol);

[t, u] = ode15s(@pde_aghf, tout, u0, options);




function dudt = pde_aghf(t, u, n_states, Nx, G_inv, aghf)
    % Nx: number of space discretizations
    dudt = zeros(Nx, n_states);

    % k = 50000;
    % G_inv = diag(1 / [k k 1]);
    for ii = 1 : Nx
        if (ii == 1) || (ii == n)
            dudt(ii, :) = zeros(1, 3);
        else
            u_curr = u(ii, :)';
            u_prev = u(ii - 1, :)';

            dudt(ii) =  ones(1, 3);
            %
            
        end
    end
end

% helper function
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    xt_0(4) = X0(4) + sin(pi*(t/T));
    
end


% function get_pL_pu(u)
%     dL_dy = obj.get_pL_py(q, qd, v, yd, obj.lambda, obj.l, obj.mass);
% end

% function get_Fd(u)
%     M = obj.mass_func(obj.mass, obj.l, q);
%     C = obj.cor_func(obj.mass, obj.l, q, qd);
%     g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
    
%     qdd = M \ (obj.B*v - C*qd -g);
    
%     Fd = [qd;
%           qdd;
%           zeros(obj.Nact,1)];
% end
