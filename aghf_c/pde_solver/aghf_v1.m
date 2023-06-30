clear; clc; close all;

% trying aghf for the single pendulum

% initial condition

% for discretizing space
Nx = 200; 
X_ini = 0.0;
X_fin = 1.0;
x_grid = linspace(X_ini, X_fin, Nx);
n_states = 3;
u_ini = [-pi/2; 0; 0];
u_fin = [0.0; 0; 0];
u0 = zeros(Nx, n_states);
u0(:, 1) = u_ini + (x_grid / x_fin) * (u_fin(1) - u_ini(1));
u0(:, 2) = u_ini + (x_grid / x_fin) * (u_fin(2) - u_ini(2)); % might need sine
u0(:, 3) = u_ini + (x_grid / x_fin) * (u_fin(3) - u_ini(3)); % might need sine

% independent variables for ode integration
Nt = 200;
t0 = 0.0; 
tf = 100;
tout = linspace(t0, tf, Nt);% might be better to use logspace
nout = Nt;

% ode integration
reltol = 1e-4;
abstol = 1e-4;
options = odeset('RelTol', reltol, 'AbsTol', abstol);
[t, u] = ode15s(@pde_aghf, tout, u0, options);

function get_pL_pu(u)
    dL_dy = obj.get_pL_py(q, qd, v, yd, obj.lambda, obj.l, obj.mass);
end

function get_Fd(u)
    M = obj.mass_func(obj.mass, obj.l, q);
    C = obj.cor_func(obj.mass, obj.l, q, qd);
    g = obj.gravity_func(obj.mass, obj.l, q); %gravity vector
    
    qdd = M \ (obj.B*v - C*qd -g);
    
    Fd = [qd;
          qdd;
          zeros(obj.Nact,1)];
end


function dudt = pde_aghf(t, u)
    Nx = size(u, 1); % number of space discretizations
    dudt = zeros(Nx, n_states);
    k = 50000;
    G_inv = diag(1 / [k k 1]);
    for ii = 1 : Nx
        if (ii == 1) || (ii == n)
            dudt(ii, :) = zeros(1, 3);
        else
            dudt(ii) =  ones(1, 3);
        end
    end
end