% Generates and stores the analytic N(.) + k*M(.) for a pendulum.
% Also stores L

function NM_expr = generate_NM(NB, Nact, m_v, l_v, mass_func, cor_func, gravity_func, fp_store, fp_L)

% Design for when NB=Nact. Not sure what will happen otherwise.
g_v = 9.81;
k_sym = sym('k_sym', [1, 1], 'real'); % k of the riemmanian metric

x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
xddd = sym('xddd', [2*NB, 1], 'real');
q = x(1 : NB);
qd = x(NB + 1 : 2 * NB);     

% Symbolic dynamics
M = mass_func(m_v, l_v, q);
C = cor_func(m_v, l_v, q, qd);
g = gravity_func(m_v, l_v, q);
F_bar_inv = blkdiag(eye(NB), M);
D = diag([k_sym * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
% G_inv = simplify(inv(G), 'Steps', 100);
G_inv = inv(G);

% compute inverse of inertia matrix
if isa(M, 'sym')
    % D_inv = simplify(inv(M), 'Steps', 100);
    D_inv = inv(M);
else
    D_inv = inv(M);
end

% Form the lagrangian
F_d = [qd; -D_inv * (C * qd + g)];
L = (xd - F_d)' * G * (xd - F_d);

% Partials of the lagrangian
pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real'); % this can also be computed by hand...
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end

% now we want to compute d/dt of pL_pxd
% for that we will create symbols that are functions of time
syms t 'real';
X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));
% Make the symbols functions of time
for ii = 1 : 2 * NB
    % Commented a different way to the the same thing
    % eval("syms " + "x" + num2str(ii) + "(t)");
    % eval("syms " + "xd" + num2str(ii) + "(t)");
    % eval("syms " + "xdd" + num2str(ii) + "(t)");
    % X_t(ii) = eval("x" + num2str(ii) + "(t)");
    % Xd_t(ii) = eval("xd" + num2str(ii) + "(t)");
    % Xdd_t(ii) = eval("xdd" + num2str(ii) + "(t)");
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
new_vars = [xd; xdd; x; xd; xdd];


% replace the state symbolic variables with the state symbolic
% variables that depend on time because we will differentiate
% over time
pL_pxd_time = subs(pL_pxd, [x; xd], [X_t; Xd_t]);
dt_pL_pxd_time = diff(pL_pxd_time, t);
% now we replace diff(.) by the symbol that represents that
dt_pL_pxd = subs(dt_pL_pxd_time, diff_vars, new_vars);

% Now we form the rhs of the AGHF
p1 = G_inv * dt_pL_pxd;
p2 = - ( G_inv * pL_px );
aghf_rhs = p1 + p2;

NM_expr = subs(aghf_rhs, 1/k_sym, 0);

% AGHF = p1 + p2 = N(.) + k*M(.) + 1/k * T(.)
% Obtain N(.) and M
% We ignore T(.) because we are letting k->\infty

NM_expr = reshape(NM_expr, [1, 2*NB]);
% Simplify the expression we will store
% NM_expr = simplify(NM_expr, 'Steps', 1);

% x = sym('x', [2*NB, 1], 'real');
% xd = sym('xd', [2*NB, 1], 'real');
% xdd = sym('xdd', [2*NB, 1], 'real');
% k_sym = sym('k_sym', [1, 1], 'real'); % k of the riemmanian metric

% Simplify the expression we will store
% L = simplify(L, 'Steps', 100);

% Create a cell array with the variables
vars_NM = {};
vars_L = {};

% x
for ii = 1 : 2 * NB
    vars_NM{1, end + 1} = x(ii);
    vars_L{1, end + 1} = x(ii);
end

% xd
for ii = 1 : 2 * NB
    vars_NM{1, end + 1} = xd(ii);
    vars_L{1, end + 1} = xd(ii);
end

% xdd
for ii = 1 : 2 * NB
    vars_NM{1, end + 1} = xdd(ii);
end

% k
vars_NM{1, end + 1} = k_sym;
vars_L{1, end + 1}  = k_sym;

matlabFunction(NM_expr, "Vars", vars_NM, 'File', fp_store);
matlabFunction(L, "Vars", vars_L, 'File', fp_L);
end






