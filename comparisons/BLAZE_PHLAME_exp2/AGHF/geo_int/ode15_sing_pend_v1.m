% Use ode15s to solve the pde of the single pendulum. We will reduce the dimensionality of the problem
% due to the fact that the first element of N and the second element of M encode the same information
% about th dynamics.

close all;
clear all;
clc;

% Pendulum parameters
m_v = 1;
l_v = 1;
g_v = 9.81;

% parameters for aghf
X0 = [-pi/2; 0.0];
Xf = [pi/2; 0.0];
T = 1.0;
N_t = 6;
t_stack = linspace(0, T, N_t);
nx = 2;
k_sym = sym('k_sym', [1, 1], 'real');

% parameters for pdepe
m_pdepe = 0;
pde_fun = @(t, s, x, DxDt) pdefun_single_pendulum(t, s, x, DxDt, k_sym, m_v, l_v, g_v);
ic_fun = @(t) icfun_single_pendulum(t, X0, Xf, T);
bc_fun = @(tl, xl, tr, xr, s) bcfun_single_pendulum(tl, xl, tr, xr, s, X0, Xf);
opts_pde = odeset('AbsTol', 1e-2);
x_matrix = sym('x_mat', [nx, N_t], 'real');


[M_d, N_d] = get_M_N_discrete_pdepe(m_pdepe, x_matrix, pde_fun, ...
    ic_fun, bc_fun, t_stack, k_sym);

% now we get M and N simplified according to the trick described
% in the first line of the code
M_l = M_d(2, :);
N_l = N_d(2, :);

% replace the boundary condition with numeric values
fprintf("Replacing numeric values \n");
M_l_replaced = subs(M_l, [x_matrix(:, 1), x_matrix(:, end)], [X0, Xf] );
M_l_replaced = M_l_replaced';
N_l_replaced = subs(N_l, [x_matrix(:, 1), x_matrix(:, end)], [X0, Xf] );
N_l_replaced = N_l_replaced';
fprintf("Creating M_l_func and N_l_func \n");
M_l_func = matlabFunction(M_l_replaced(:), "Vars", {x_matrix(:)});
N_l_func = matlabFunction(N_l_replaced(:), "Vars", {x_matrix(:)});

% M_l_sum_func = matlabFunction(sum(M_l_replaced(:).^2), "Vars", {x_matrix(:)});

%% now ode15i
init_traj = pde_ic_vec(t_stack, X0, Xf, T);
y0 = init_traj(:); % this might be wrong
yp0 = ones(length(y0), 1)*0.01;
idae_lambda = @(s, y, yp) M_N_idae(s, y, yp, M_l_func, N_l_func);
Ns = 200;
smax = 1;
s_span =[0 logspace(-4,log10(smax),Ns-1)];
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
% [y0, yp0] = decic(idae_lambda, 0, y0, ...
%     [1; 1; zeros(length(y0)-4, 1); 1; 1], yp0, []);

[s_sol, y_sol] = ode15i(idae_lambda, s_span, y0, yp0, options);

%% helper functions

function res = M_N_idae(s, y, yp, M_l_func, N_l_func)
    p1 = N_l_func(y);
    p2 = M_l_func(y);
    % we get the evolution of the second state
    y2_dot = yp(2 : 2 : end );
    p1 = y2_dot - p1;
    res = [p1; p2]; 
end

function out = M_N_dae(s, y, M_l_func, N_l_func)
    p1 = N_l_func(y);
    p2 = M_l_func(y);
    out = [p1; p2];
end

function xt_0 = pde_ic_vec(t, X0, Xf, T)
    
    xt_0 = X0 + t.*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3, :) = X0(3) + sin(pi*(t/T));
    
end

% ode integration functions
function [x_next] = rk4(x_now, f, h)
    % x_now: col vector : current x
    % f : function : R^n -> R^n, RHS of the ode
    % h : float : step size
    k1 = f(x_now);
    k2 = f(x_now + k1 * h / 2);
    k3 = f(x_now + k2 * h / 2);
    k4 = f(x_now + k3 * h);
    x_next = x_now + ( (k1 + 2 * k2 + 2 * k3 + k4) * h ) / 6;
end

function [x_next] = fwd_euler(x_now, f, h)
    x_dot = f(x_now);
    x_next = x_now + x_dot * h;
    % x_dot(1 : 2)
    % x_dot(end - 1 : end)
    % fprintf("------------------\n")
end

% functions to discretize M and N

function [M_d, N_d] = ...
    get_M_N_discrete_pdepe(m, x_matrix, pde, ic, bc, xmesh, k, varargin)
    % t (time) in this code refers to s for our homotopy

    xmesh = xmesh(:); % mesh for space
    nx = length(xmesh); % number of discrete points for space

    % initialize the nx-1 pooints xi where functions will be evaluated
    % and as many coefficients in the difference formula as possible.
    xL = xmesh(1 : end - 1);
    xR = xmesh(2 : end);
    xM = xL + 0.5 * (xR-xL);

    xi = xM; % we will use central difference ?
    zeta = xi;
    xim = xi .^ m; % all ones ...
    
    zxmp1 = (zeta .^ (m + 1) - xL .^ (m + 1)) / (m + 1); % distances
    xzmp1 = (xR .^ (m + 1) - zeta .^ (m + 1)) / (m + 1); % distances

    temp = feval(ic, xmesh(1), varargin{:});
    npde = length(temp);    

    [~, M_d, N_d] = pdeodes(x_matrix(:));
    % fprintf("Starting to create functions for M and N discrete \n");
    % M_d_func = matlabFunction(M_d, "Vars", {x_matrix, k});
    % N_d_func = matlabFunction(N_d, "Vars", {x_matrix, k});
    % fprintf("Finished creating functions for M and N discrete \n");


%---------------------------------------------------------------------------
% Nested functions
%---------------------------------------------------------------------------
    function [up, mich, nate] = pdeodes(y)
        tnow = 0;
        % Assemble the difference equations and evaluate the time
        % derivatives for the ODE system.

        u = reshape(y, npde, nx);
        up = sym(zeros(npde, nx)); % where we will store du / dt
        
        % up = k * mich() + nate() + 1/k * troy()
        mich = sym(zeros(npde, nx));
        nate = sym(zeros(npde, nx));
        troy = sym(zeros(npde, nx));


        % first point in space
        [U, Ux] = pdentrp_ces(m, xmesh(1), u(:, 1), xmesh(2), u(:, 2), xi(1));
        [cL, fL, sL] = feval(pde, xi(1), tnow, U, Ux, varargin{:});
        % evaluate the boundary conditions
        [pL, qL, pR, qR] = feval(bc, xmesh(1), u(:, 1), xmesh(nx), u(:, nx), tnow, varargin{:});

        % Left boundary
        up(:, 1) = pL;
        mich(:, 1) = pL;
        nate(:, 1) = pL;
        troy(:, 1) = pL;


        % idx = (qL ~= 0 );
        % denom = (qL(idx)/xmesh(1)^m) .* (zxmp1(1)*cL(idx));
        % denom(denom == 0) = 1;
        % up(idx,1) = ( pL(idx) + (qL(idx)/xmesh(1)^m) .* ...
        %               (xim(1)*fL(idx) + zxmp1(1)*sL(idx))) ./ denom;

        % Interior points
        for ii = 2 : nx - 1
            fprintf("Constructing M and N discrete %d / %d \n", ii, nx - 1);
            [U, Ux] = pdentrp_ces(m, xmesh(ii), u(:, ii), xmesh(ii+1), u(:, ii+1), xi(ii));
            [cR, fR, sR] = feval(pde, xi(ii), tnow, U, Ux, varargin{:});

            % to approximate the derivative it appears to use center
            % difference. However, it doesn't seem to be dividing
            % by delta x or something linke that.
            % to approximate c() and s() at the mesh point I do not know 
            % what is being used
            denom = zxmp1(ii) * cR + xzmp1(ii-1) * cL;
            denom(denom == 0) = 1; % to avoid dividing by zero?
            up(:, ii) = ((xim(ii) * fR - xim(ii-1) * fL) + ...
                          (zxmp1(ii) * sR + xzmp1(ii-1) * sL)) ./ denom;

            nate(:, ii) = (xim(ii) * fR - xim(ii-1) * fL) ./ denom;
            both_mich_troy = (zxmp1(ii) * sR + xzmp1(ii-1) * sL) ./ denom;
            mich(:, ii) = simplify([0; both_mich_troy(2)] ./ k, 'Steps', 10);
            troy(:, ii) = simplify([both_mich_troy(1); 0] .* k, 'Steps', 10);

            cL = cR;
            fL = fR;
            sL = sR;
        end

        % right boundary
        up(:, nx) = pR;
        mich(:, nx) = pR;
        nate(:, nx) = pR;
        troy(:, nx) = pR;

    end

    function [U, Ux] = pdentrp_ces(m, xL, uL, xR, uR, xout)
        % [U, Ux] = pdentrp_ces(m, xL, uL, xR, uR, xout) uses solution
        % values uL at xL and uR at xR for successive mesh points xL < xR
        % to interpolate the solution values U and the partial derivative
        % with respect to x, Ux, at argument xout(i) with
        % xL <= xout <= xR.
        % Inputs:
        % -------
        % uL and uR are column vectors.
        % Outputs:
        % Column i of the output arrays U, Ux corresponds to xout(i)
        
        xout = xout(:)';
        nout = length(xout);
        U = uL(:, ones(1, nout));
        Ux = zeros(size(U));
        uRL = uR - uL;
        % use singular interpolant on all subintervals
        if m == 0
            U = U + uRL * ( (xout - xL) / (xR - xL));
            Ux =    uRL * ( ones(1, nout) / (xR - xL));
        else
            error('Only implemented for m=0');
        end
    end

end

function [c, f, a] = pdefun_single_pendulum(t, s, x, DxDt, k, m_v, l_v, g_v)
    % hard coded for single pendulum
    c = [1; 1];
    % f = [k * (DxDt(1) - x(2)); m_v^2 * l_v^4 * (DxDt(2) + (g_v/l_v) * cos(x(1))) ];
    f = [ (DxDt(1) - x(2)); (DxDt(2) + (g_v/l_v) * cos(x(1))) ];
    a = [ 
        (g_v/k) * (sin(x(1)) * m_v^2 * l_v^3 * (DxDt(2) + (g_v/l_v) * cos(x(1)) ) );
        (k/(m_v^2 * l_v^4)) * (DxDt(1) - x(2))
    ];
end

function [pl, ql, pr, qr] = bcfun_single_pendulum(tl, xl, tr, xr, s, X0, Xf)
    pl = xl - X0;
    ql = zeros(length(X0), 1);
    
    pr = xr - Xf;
    qr = zeros(length(X0), 1);
end

function xt_0 = icfun_single_pendulum(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3) = X0(3) + sin(pi*(t/T));
   
    
end

% Helper functions to extract controls and forward simulate the solution
function [dxdt] = single_pendulum_dynamics(t, x, u, time_u, m_v, l_v, g_v)
    q = x(1);
    qd = x(2);
    u_curr = interp1(time_u, u, t);
    qdd = (-g_v/l_v) * cos(q) + (u_curr / m_v * l_v^2);
    dxdt = [qd; qdd];
end

function [U_full] = extract_controls(sol, int_grids, t_stack, m_v, l_v, g_v)
    % hard coded for single pendulum
    tpoints_new = int_grids;
    T = t_stack(end);
    % budrift = zeros(1, tpoints_new);
    bufull = zeros(2, tpoints_new);
    tnew = linspace(0, T, tpoints_new);
    p = zeros(2, tpoints_new);

    for ii = 1 : 2
        p(ii, :) = spline(t_stack, sol(ii, :), tnew);
    end
    
    t0 = 0;
    x_state_init = p(:, 1);
    q_0 = x_state_init(1);
    qd_0 = x_state_init(2);
    [~, drift0] = get_F_bar_inv_F_d(q_0, qd_0, m_v, l_v, g_v);
    dp = [drift0 diff(p.') .'/ (T / (tpoints_new - 1))];

    for ii = 1 : tpoints_new
        q = p(1, ii);
        qd = p(2, ii);
        [F_bar_inv, drift] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v);
        bufull(:, ii) = F_bar_inv * ( dp(:, ii) - drift );
    end
    U_full = interp1(tnew, bufull', t_stack);
    U_full = U_full';
end

function [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v)
    F_bar_inv = diag([1, m_v*l_v^2]);
    x2 = qd;
    x1 = q;
    F_d = [x2; (-g_v / l_v) * cos(x1)];
end
