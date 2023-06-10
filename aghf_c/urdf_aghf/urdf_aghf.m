clc; clear;
urdf_filename = '/home/cesarramos/repos/DRD/urdf/kinova.urdf';
% urdf_filename = '/home/cesarch/repos/DRD/urdf/3bars.urdf';
% urdf_filename = '/home/cesarch/repos/CesarCode/urdf_aghf/urdf/double_pend.urdf';

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
s_aghf = makefuns_aghf();

% parameters of the sytem
n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% parameters for aghf
% Y0 = [pi/2; zeros(n-1, 1); zeros(n, 1); zeros(m_dim, 1)];
Y0 = [pi/2; ones(n-1, 1); ones(n, 1); 20*ones(m_dim, 1)];
Yf = [0.0; -pi/2; zeros(n-2, 1); zeros(n, 1); zeros(m_dim, 1)];
% Y0 = [0; 0; 0];
% Yf = [pi/2; 0; 0];
T = 1.0;
N = 200;
Ns = 200;

smax = 200;
lambda = 5000000;

tstack = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
G = eye(2*n+m_dim, 2*n+m_dim);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

% ode params and solve AGHF
opts = odeset('AbsTol',1e-2);
m = 0;
tic
sol = pdepe(m, ...
    @(t, s, y, DyDt) s_aghf.func_pde(t, s, y, DyDt, G, model, n, m_dim, B),...
    @(t) func_ic(t, Y0, Yf, T), ...
    @(tl, xl, tr, xr, s) func_bc(tl, xl, tr, xr, s, Y0, Yf), ...
    tstack, s,opts);
toc

%% Extracting out inputs and forward simulating dynamics
Y_sol = zeros(2*n + m_dim, N);
Yd_sol = zeros(2*n + m_dim, N);

for ii = 1 : (2*n + m_dim)
    [qi, dqi] = pdeval(m, tstack, sol(end, :, ii), tstack);
    Y_sol(ii, :) = qi';
    Yd_sol(ii, :) = dqi';
end

X_sol = Y_sol(1 : 2*n, :);
Xd_sol = Yd_sol(1 : 2*n, :);
U_sol = Y_sol(2*n+1 : end, :);
Ud_sol = Yd_sol(2*n+1 : end, :);
x0 = Y0(1 : 2*n);
[t, X_ode] = ode15s(@(t, x) ode_func(t, x, U_sol, tstack, n, model, B), tstack, x0, opts);

%%
figure(2);
hf_sol = sol;
idx_1 = 15;
idx_2 = 16;
X = hf_sol(1, :, idx_1);
Y = hf_sol(1, :, idx_2);
plot(X,Y,'k','LineWidth',2);
hold on;
X_e = hf_sol(end, :, idx_1);
Y_e = hf_sol(end, :, idx_2);
plot(X_e,Y_e,'r','LineWidth',2);

%%
figure(3);
plot(tstack, Y_sol(1, :), 'k'); hold on; plot(tstack, X_ode(:, 1), 'r');
legend("solution from pde", "forward simulation");
%% visualizing deformation
% figure(2)                              
% hf_sol = sol;
% X = hf_sol(1, :, 1);
% Y = hf_sol(1, :, 2);
% h3 = plot(X,Y,'k','LineWidth',2);
% grid ON;
% title('2D configuration space curve');
% xlabel('q1');
% ylabel('q2');
% hold on;
% pause;
% 
% for i=1:Ns
%     X=hf_sol(i,:,1);h3.XDataSource='X';
%     Y=hf_sol(i,:,2);h3.YDataSource='Y';
%     refreshdata(h3,'caller');
%     drawnow;
%     pause(0.05);
% end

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
    model = create_model_from_urdf(urdf_filename);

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
    toc    

    % store solution
    save(fp_soln, "sol");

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
    y_dot = DyDt;
    % pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G);
    pL_py = s_aghf.get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot);

    c = diag(G);
    f = pL_pyd;
    a = -pL_py;

end

% function pL_py = get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G)
%     % M: intertia matrix
%     % C: coriolis term
%     % dM_dq: partial of inertia matrix with respect to q
%     % dC_dx: partial of C with respect to x
%     % n : dimension of q (number of joints)
%     % m : dimension of u(number of control signals)
%     % B: 
%     % lambda: 
%     % q: 
%     % qd: 
%     % qdd: 
%     % u: 
%     % ud: 
%     % Note:
%     % y = [q; qd; u], dim(y) = 2*n + m
%     % x = [q; qd]
% 
%     pF_d_py = zeros(2*n + m, 2*n+m);
%     pF_d_py(1 : n, n + 1 : 2 * n) = eye(n);
% 
%     % Block Z
%     dC_dy = zeros(n, 2*n + m);
%     dC_dy(:, 1 : 2*n) = dC_dx;
%     Minv = inv(M);
%     Minv_t = tensor(Minv);
%     dMdq_t = tensor(dM_dq);
%     C_t = tensor(C);   
% 
%     % Z_2
%     % z2_2
%     % z2_2 = Minv * dC_dy;
%     z2_2 = M \ dC_dy;
%     % z2_1
%     pMinv_pq = ttt(-Minv_t, ttm(dMdq_t, Minv, 2), 1);
%     pMinv_py = zeros(n, n, 2*n+m);
%     pMinv_py(:, :, 1 : n) = pMinv_pq;
%     % z2_1_t = ttt(tensor(pMinv_py), C_t, 1);
%     z2_1_t = ttv(tensor(pMinv_py), C, 1);
%     z2_1 = zeros(n, 2*n+m);
%     z2_1 = z2_1_t;
%     % z2    
%     z2 = z2_1 + z2_2;
% 
%     % Z_1
%     % z1_1 = double(squeeze( ttt(tensor(pMinv_py), tensor(B*u), 1) ));
%     z1_1 = double(ttv(tensor(pMinv_py), B*u, 1));
%     pu_py = zeros(m, 2*n + m);
%     pu_py(:, 2*n+1: 2*n +m) = eye(m);
%     % z1_2 = Minv * B * pu_py;
%     z1_2 = M \ (B * pu_py);
% 
%     % Z
%     z1 = z1_1 + z1_2;
%     Z = z1 - z2;
%     pF_d_py(n+1 : 2 * n, :) = Z;
% 
%     % now the other components to obtain pL_py, L the lagrangian
%     F_d = zeros(2*n + m, 1);
%     F_d(1 : n) = qd;
%     % F_d(n+1 : 2 * n) = Minv * (B*u - C);
%     F_d(n+1 : 2 * n) = M \ (B*u - C);
% 
%     y_dot = [qd; qdd; ud];
%     p1 = (pF_d_py.') * G * F_d;
%     p2 = (F_d.') * G * pF_d_py;
%     p2 = p2.';
%     p3 = -2 * (pF_d_py.') * G * y_dot;
% 
%     pL_py = p1 + p2 + p3; % check why p2 is requiring a transpose    
% end