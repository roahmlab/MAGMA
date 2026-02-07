% Use pdepe discretization scheme with the projection method.
close all;
clear all;
clc;

% pendulum parameters
m_v = 1;
l_v = 1;
g_v = 9.81;

% parameters for aghf
X0 = [-pi/2; 0.0];
Xf = [pi/2; 0.0];
T = 1.0;
N_t = 100;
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

%% we replace the boundary conditions with the numeric values
fprintf("Replacing numeric values \n");
M_d_replaced = subs(M_d, [x_matrix(:, 1), x_matrix(:, end)], [X0, Xf] );
N_d_replaced = subs(N_d, [x_matrix(:, 1), x_matrix(:, end)], [X0, Xf] );
fprintf("Creating M_d_func and N_d_func \n");
M_d_func = matlabFunction(M_d_replaced(:), "Vars", {x_matrix(:)});
N_d_func = matlabFunction(N_d_replaced(:), "Vars", {x_matrix(:)});
fprintf("Computing jacobian and jacobian function \n");
[jac_M, jac_M_func] = get_jacobian_m(M_d_replaced, x_matrix);
fprintf("Finished computing jacobian and jacobian function \n");
%% get the straight line initial trajectory
init_traj = pde_ic_vec(t_stack, X0, Xf, T);
% ode_lambda = @(t, x) pendulum_dynamics(t, x, @(t) 2 * t, mass_func, ...
%     cor_func, gravity_func, mass_v, l_v);
% [t_sol, x_sol] = fwd_integrate(ode_lambda, t_stack, X0);

%% Run the projection method
delta_s = 1e-5;
tol = 1e-5;
% M_deform = 1e6;
M_deform = 7000;

G_mat = [1, 0; 0, m_v^2 * l_v^4];
x_curr = init_traj(:);
int_grids = 1000; % to extract the controls
print_step = 1000;
store_step = 7000;
plot_step = 7000;
diag_mode = true; % false: will avoid all the functions that are 
% not related to performance

tic;
[progress_cont] = run_projection_method(delta_s, tol, M_deform, G_mat, ...
    init_traj(:), int_grids, store_step, print_step, ...
    N_d_func, M_d_func, jac_M_func, nx, N_t, ...
    t_stack, m_v, l_v, g_v, X0, plot_step, diag_mode);
t_fin = toc;
t_fin
%% Helper functions

% functions to plot
function make_plots(progress_cont, idx, nx, N_t, init_traj, int_grids, t_stack, ...
    m_v, l_v, g_v, X0)
    % init_traj is a column vector    
    init_traj_stacked = reshape(init_traj, [nx, N_t]);

    x_next = progress_cont.x_next_cont(:, idx);
    x_tilde_next = progress_cont.x_tilde_next_cont(:, idx);
    n_value = progress_cont.n_value_cont(:, idx);
    err_g = progress_cont.err_g_cont(:, idx);
    ngn = progress_cont.ngn_cont(:, idx);
    s_value = progress_cont.s_value_cont(:, idx);
    
    % we first extract the controls and forward simulate
    x_next_stacked = reshape(x_next, [nx, N_t]);
    U_full = extract_controls(x_next_stacked, int_grids, t_stack, m_v, l_v, g_v);
    u = U_full(2, :);
    ode_func = @(t, x) single_pendulum_dynamics(t, x, u, t_stack, m_v, l_v, g_v);
    [t_sol, x_fwd] = ode45(ode_func, t_stack, X0);
    x_fwd = x_fwd';

    % Plot performance
    close all;
    figure(1);
    subplot(2, 1, 1);
    plot(t_stack, init_traj_stacked(1, :)); hold on;
    plot(t_stack, x_next_stacked(1, :)); hold on;
    plot(t_stack, x_fwd(1, :));
    legend("Initial trajectory", "PDE solution", "forward simulated with ..." + ...
        "extracted_controls");
    title("State q");

    subplot(2, 1, 2);
    plot(t_stack, init_traj_stacked(2, :)); hold on;
    plot(t_stack, x_next_stacked(2, :)); hold on;
    plot(t_stack, x_fwd(2, :))
    
    % Plot ngn evolution
    figure(2);
    plot( progress_cont.s_value_cont(:, 1:idx), progress_cont.ngn_cont(:, 1 : idx));
    set(gca, 'YScale', 'log');
    title("ngn evolution | smax=" + num2str(s_value, 3));

end
% run pdepe and compare on timing

function [progress_cont] = run_projection_method(delta_s, tol, M_deform, G_mat, ...
    init_traj, int_grids, store_step, print_step, N_d_func, M_d_func, ...
    jac_M_func, nx, N_t, t_stack, m_v, l_v, g_v, X0, plot_step, diag_mode)
    % init_traj : column vector
    progress_cont = [];
    
    % initial trajectory
    x_curr = init_traj;
    n_vec = length(x_curr);

    if diag_mode
        n_elem_store = floor(M_deform / store_step) + 1;
    
        x_next_cont = zeros(n_vec, n_elem_store); % each column is a vector x_next
        x_tilde_next_cont = zeros(n_vec, n_elem_store);
        n_value_cont = zeros(n_vec, n_elem_store); % each column is a vector n_value
        err_g_cont = zeros(1, n_elem_store);
        ngn_cont = zeros(1, n_elem_store);
        s_value_cont = zeros(1, n_elem_store);
        idx_container = 1;
    end

    for ii = 1 : M_deform
        [x_next, x_tilde_next, n_iter, err_g, n_value] = ...
            standard_projection_step(N_d_func, M_d_func, delta_s, @rk4, ...
                tol, x_curr, jac_M_func);

        if diag_mode
            n_stacked = reshape(n_value, [nx, N_t]);
            ngn = sum(sum(n_stacked .* (G_mat * n_stacked)));
    
            if mod(ii, print_step) == 0
                fprintf("Deforming: ii: %d \t n_iter = %d \t N_G_N = %f  norm(M): %f --" + ...
                    "norm(x_ini-x_next) = %f \n",...
                    ii, n_iter, -ngn, err_g, norm(init_traj-x_next));                
            end

            if mod(ii, store_step) == 0
                x_next_cont(:, idx_container) = x_next;
                x_tilde_next_cont(:, idx_container) = x_tilde_next;
                n_value_cont(:, idx_container) = n_value;
                err_g_cont(1, idx_container) = err_g;
                ngn_cont(1, idx_container) = -ngn;
                s_value_cont(1, idx_container) = ii * delta_s;
    
                progress_cont.x_next_cont = x_next_cont;
                progress_cont.x_tilde_next_cont = x_tilde_next_cont;
                progress_cont.n_value_cont = n_value_cont;
                progress_cont.err_g_cont = err_g_cont;
                progress_cont.ngn_cont = ngn_cont;
                progress_cont.s_value_cont = s_value_cont;
                if mod(ii, plot_step) == 0
                    make_plots(progress_cont, idx_container, nx, N_t, init_traj, ...
                        int_grids, t_stack, m_v, l_v, g_v, X0)
                    % pause
                end
                idx_container = idx_container + 1;    
            end
        end
        % update for next iteration
        x_curr = x_next;
    end

    % put all storage in one dict
    % progress_cont.x_next_cont = x_next_cont;
    % progress_cont.x_tilde_next_cont = x_tilde_next_cont;
    % progress_cont.n_value_cont = n_value_cont;
    % progress_cont.err_g_cont = err_g_cont;
    % progress_cont.ngn_cont = ngn_cont;
    % progress_cont.s_value_cont = s_value_cont;

end

function [y_next, y_tilde_next, n_iter, err_M, n_value] = ...
    standard_projection_step(N_func, M_func, delta_s, int_scheme, tol, y_now, jac_M_func)
    % --------------------------------------------------------------%
    % Implementation of Algorithm 4.2 (Standard Projection Method) page 110
    % from the book "Geometric Numerical Integration" by Hairer, ...
    % --------------------------------------------------------------%

    % Solves {y(t) | ydot = f(y) and g(y) = 0 \forall t}
    dim_codomain_M = size( M_func( y_now), 1);
    curr_lambda = zeros(dim_codomain_M, 1);
    y_tilde_next = int_scheme(y_now, N_func, delta_s);
    err_M = norm(M_func(y_tilde_next));

    n_iter = 0;
    if err_M <= tol
        y_next = y_tilde_next;
    else
        while (err_M > tol)
            delta_lambda = get_delta_lambda(jac_M_func, y_tilde_next, curr_lambda, M_func);
            curr_lambda = curr_lambda + delta_lambda;
            jac_value = jac_M_func(y_tilde_next);
            % for now we just handle the case where jac_value is a matrix
            projection_val = jac_value' * curr_lambda;
            y_next = y_tilde_next + projection_val; % check if we modifying the boundary

            err_M = norm(M_func(y_next));
            n_iter = n_iter + 1;

        end
    end
    n_value = N_func(y_next);
end

function delta_lambda = get_delta_lambda(jacobian_M, y_tilde, curr_lambda, M_func)
    jac_val = jacobian_M(y_tilde);
    p1 = - pinv(jac_val * jac_val');
    extra_val = jac_val' * curr_lambda;
    p2 = M_func(y_tilde + extra_val);
    delta_lambda = p1 * p2;
end

% projection method functions
function [jac_M, jac_M_func] = get_jacobian_m(M_d_matrix, x_matrix)
    % x_matrix_aligned = x_matrix(:, 2 : end - 1);
    x_matrix_aligned = x_matrix(:);
    % x_matrix_aligned = x_matrix_aligned(:);

    M_d_vector = M_d_matrix(:);

    jac_M = jacobian(M_d_vector, x_matrix_aligned);
    jac_M_func = matlabFunction(jac_M, "Vars", {x_matrix(:)});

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

% function [U_full] = extract_controls(sol, int_grids, t_stack, m_v, l_v, g_v)
%     % hard coded for single pendulum
%     tpoints_new = int_grids;
%     T = t_stack(end);
%     % budrift = zeros(1, tpoints_new);
%     bufull = zeros(2, tpoints_new);
%     tnew = linspace(0, T, tpoints_new);
%     p = zeros(2, tpoints_new);

%     for ii = 1 : 2
%         p(ii, :) = spline(t_stack, sol(ii, :), tnew);
%     end
    
%     t0 = 0;
%     x_state_init = p(:, 1);
%     q_0 = x_state_init(1);
%     qd_0 = x_state_init(2);
%     [~, drift0] = get_F_bar_inv_F_d(q_0, qd_0, m_v, l_v, g_v);
%     dp = [drift0 diff(p.') .'/ (T / (tpoints_new - 1))];

%     for ii = 1 : tpoints_new
%         q = p(1, ii);
%         qd = p(2, ii);
%         [F_bar_inv, drift] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v);
%         bufull(:, ii) = F_bar_inv * ( dp(:, ii) - drift );
%     end
%     U_full = interp1(tnew, bufull', t_stack);
%     U_full = U_full';
% end

% function [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v)
%     F_bar_inv = diag([1, m_v*l_v^2]);
%     x2 = qd;
%     x1 = q;
%     F_d = [x2; (-g_v / l_v) * cos(x1)];
% end