clear; clc; close all;
FP_FOLDER_CPS = '/home/cesarch/repos/CesarCode/urdf_aghf/ckp';
% kinova_fp = '/home/cesarch/repos/DRD/urdf/kinova.urdf';
kinova_fp = '/home/awdw/geo_roahm/DRD/urdf/kinova.urdf';

% lambda_vec = [5*10^2, 5*10^4, 5*10^5, 5*10^6, 5*10^7, 5*10^8];
lambda_vec = [5*10^2, 5*10^5, 5*10^6, 5*10^7, 5*10^8];
smax_vec = [100 500, 1000, 10000];

n = 7; % should be moved somewhere else
m_dim = n;
Y0 = [pi/2; ones(n-1, 1); ones(n, 1); 20*ones(m_dim, 1)];
Yf = [0.0; -pi/2; zeros(n-2, 1); zeros(n, 1); zeros(m_dim, 1)];
T = 1.0;
N = 200;
Ns = 200;
de_opts = odeset('AbsTol',1e-2);
m = 0;

for ii = 1 : length(lambda_vec)
    for jj = 1 : length(smax_vec)
        fprintf("ii: %d jj: %d \n ", ii, jj);
        lambda = lambda_vec(ii);
        smax = smax_vec(jj);
        fn_soln = strcat("v2_lambda_", string(lambda), "_smax_", string(smax), "kinova.mat");
        fp_soln = strcat(FP_FOLDER_CPS, "/", fn_soln);
        run_all(kinova_fp, Y0, Yf, T, N, Ns, lambda, smax, de_opts, m, fp_soln);
    end
end

%% helpers
function run_all(urdf_fp, Y0, Yf, T, N, Ns, lambda, smax, de_opts, m, fp_soln)
    % urdf_fp: str: urdf filepath
    % Y0: initial state [x0; u0], x0 from state space states, u0 controls
    % Yf: final state
    % T: final time for the simulation
    % N: number of samples for time
    % Ns: number of samples for s
    % lambda: float: controls penalization on dynamics violation
    % smax: float: maximum value for deformation of the curve
    % de_opts: ode/pde opts
    % m: parameter of pdepe, for aghf it will be 0
    
    % create the Matlab model in Roy Featherstone format
    model = create_model_from_urdf(urdf_fp);

    % parameters of the sytem
    n = model.NB;
    m_dim = n; % I assumed this
    B = eye(n, m_dim);

    % parameters for aghf
    tstack = linspace(0,T,N);          
    s = [0 logspace(-4, log10(smax), Ns-1)];
    G = eye(2*n+m_dim, 2*n+m_dim);
    G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

    tic
    sol = pdepe(m, ...
        @(t, s, y, DyDt) func_pde(t, s, y, DyDt, G, model, n, m_dim, B), ...
        @(t) func_ic(t, Y0, Yf, T), ...
        @(tl, xl, tr, xr, s) func_bc(tl, xl, tr, xr, s, Y0, Yf), ...
        tstack, s, de_opts);
    elapsed_time = toc;

    % store solution and other things to evaluate
    save(fp_soln, "sol", "elapsed_time", "Y0", "Yf", "T", "N", "Ns", "lambda", "smax", "de_opts", "m", ...
        "n", "m_dim", "tstack", "G", "B", "model");

end

function dxdt = ode_func(t, x, U, t_stack, n, model, B)
    q = x(1 : n);
    qd = x(n + 1 : 2 * n);

    %getting the right u (each iteration takes about 0.14ms)
    if t == t_stack(end)
        index_stack = find(t_stack>=t);
    else
        index_stack = find(t_stack>t);
    end
    index = index_stack(1)-1;
    
    u = U(:, index);
    [M, C, ~, ~] = differentiate_FDcrb(model, q, qd);
    qdd = M \ (B*u - C);
    dxdt = [qd; qdd];
end

function [pl, ql, pr, qr] = func_bc(tl, xl, tr, xr, s, Y0, Yf)
    state_size = length(Y0);
    pl = xl-Y0;
    ql = zeros(state_size, 1);
    pr = xr-Yf;
    qr = zeros(state_size, 1);
    end

% initial condition
function yt_0 = func_ic(t, Y0, Yf, T)
    yt_0 = Y0 + t * (Yf - Y0)/T; % straight line connecting initial point to end point
end

function [c, f, a] = func_pde(t, s, y, DyDt, G, model, n, m, B)
    q = y(1 : n);
    qd = y(n+1 : 2 * n);
    u = y(2*n + 1 : end);

    qdd = DyDt(n+1 : 2 *n);
    ud = DyDt(2*n + 1 : end);
    [M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    F_d(n + 1 : 2 * n) = M \ (B*u - C);

    pL_pyd = G*(DyDt - F_d);
    pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G);

    c = diag(G);
    f = pL_pyd;
    a = -pL_py;

end

function pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G)
    % M: intertia matrix
    % C: coriolis term
    % dM_dq: partial of inertia matrix with respect to q
    % dC_dx: partial of C with respect to x
    % n : dimension of q (number of joints)
    % m : dimension of u(number of control signals)
    % B: 
    % lambda: 
    % q: 
    % qd: 
    % qdd: 
    % u: 
    % ud: 
    % Note:
    % y = [q; qd; u], dim(y) = 2*n + m
    % x = [q; qd]

    pF_d_py = zeros(2*n + m, 2*n+m);
    pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);

    % Block Z
    dC_dy = zeros(n, 2*n + m);
    dC_dy(:, 1 : 2*n) = dC_dx;
    Minv = inv(M);
    Minv_t = tensor(Minv);
    dMdq_t = tensor(dM_dq);
    C_t = tensor(C);   

    % Z_2
    % z2_2
    % z2_2 = Minv * dC_dy;
    z2_2 = M \ dC_dy;
    % z2_1
    pMinv_pq = ttt(-Minv_t, ttm(dMdq_t, Minv, 2), 1);
    pMinv_py = zeros(n, n, 2*n+m);
    pMinv_py(:, :, 1 : n) = pMinv_pq;
    % z2_1_t = ttt(tensor(pMinv_py), C_t, 1);
    z2_1_t = ttv(tensor(pMinv_py), C, 1);
    z2_1 = zeros(n, 2*n+m);
    z2_1 = z2_1_t;
    % z2    
    z2 = z2_1 + z2_2;

    % Z_1
    % z1_1 = double(squeeze( ttt(tensor(pMinv_py), tensor(B*u), 1) ));
    z1_1 = double(ttv(tensor(pMinv_py), B*u, 1));
    pu_py = zeros(m, 2*n + m);
    pu_py(:, 2*n+1: 2*n +m) = eye(m);
    % z1_2 = Minv * B * pu_py;
    z1_2 = M \ (B * pu_py);

    % Z
    z1 = z1_1 + z1_2;
    Z = z1 - z2;
    pF_d_py(n+1 : 2 * n, :) = Z;

    % now the other components to obtain pL_py, L the lagrangian
    F_d = zeros(2*n + m, 1);
    F_d(1 : n) = qd;
    % F_d(n+1 : 2 * n) = Minv * (B*u - C);
    F_d(n+1 : 2 * n) = M \ (B*u - C);
    
    y_dot = [qd; qdd; ud];
    p1 = (pF_d_py.') * G * F_d;
    p2 = (F_d.') * G * pF_d_py;
    p2 = p2.';
    p3 = -2 * (pF_d_py.') * G * y_dot;
    
    pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose    
end