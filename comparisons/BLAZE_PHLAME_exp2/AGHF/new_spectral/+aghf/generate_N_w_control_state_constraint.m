% Symbolically generates and stores N (when there are control and state constraints), 
% two barrier functions, and a function to extract controls from a trajectory.
function generate_N_w_control_state_constraint(NB, Nact, m_v, l_v, g_v, ...
    mass_func, cor_func, gravity_func, ...
    fn_N, fn_u_real, fn_barr_control, fn_barr_states, fn_barr, ...
    fn_solve_jerk, fn_jerk_A, fn_jerk_f)

if nargin < 14
    fn_solve_jerk = [];
    fn_jerk_A = [];
    fn_jerk_f = [];
end

% This was designed for when NB=Nact. Not sure what will happen otherwise.
% THIS ASSUMES FULLY ACTUATED

% Symbolic variables
k_sym = sym('k_sym', [1, 1], 'real'); % k of the riemannian metric
% maximum magnitude for each of the controls
u_max_mag = sym('u_max', [Nact, 1], 'real');
% for the states [q; qd]
x_max_mag = sym('x_max', [2 * NB, 1], 'real');
% vector symbols
x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
q = x(1 : NB);
qd = x(NB + 1 : 2 * NB); 

% symbolic control signal
[~, u_real] = aghf.extract_point_control(x, xd, mass_func, cor_func, ...
    gravity_func, l_v, m_v);

if isempty(fn_barr_control)
    barr_control = 1;
else
    barr_control = aghf.control_constraint_bf(u_max_mag, u_real);
end

if isempty(fn_barr_states)
    barr_states = 1;
else
    barr_states = aghf.state_constraint_bf(x_max_mag, x);
end

if isempty(fn_barr_control) && isempty(fn_barr_states)
    barr = 1;
else
    barr = barr_control + barr_states;
end

% Symbolic dynamics
M = mass_func(m_v, l_v, q);
C = cor_func(m_v, l_v, q, qd);
g = gravity_func(m_v, l_v, q);
F_bar_inv = blkdiag(eye(NB), M);
D = diag([k_sym * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
G_inv = simplify(inv(G), 'Steps', 100);
% compute inverse of inertia matrix
if isa(M, 'sym')
    D_inv = simplify(inv(M), 'Steps', 100);
else
    D_inv = inv(M);
end

% Form the lagrangian
F_d = [qd; -D_inv * (C * qd + g)];
L = barr * (xd - F_d)' * G * (xd - F_d);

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

% AGHF = p1 + p2 = N(.) + k*M(.) + 1/k * T(.)
% Obtain N(.) and M
% We ignore T(.) because we are letting k->\infty

% We obtain N(.) from p1
[p1_k, p1_inv, p1_free] = aghf.get_linear_coefficient_cheat(p1, k_sym);
p1_free( NB + 1 : 2 * NB ) = subs( p1_free( NB + 1 : 2 * NB ), k_sym , 0);

% We obtain N(.) from p2
p2_simpl = p2;
p2_simpl( 1 : NB ) = 0.0;
[p2_k, p2_inv, p2_free] = aghf.get_linear_coefficient_cheat(p2_simpl, ...
    k_sym);
p2_free = subs(p2_free, k_sym, 0);

N = p1_free( NB + 1 : 2 * NB ) + p2_free( NB + 1 : 2 * NB );

% Now we rewrite N using M(.) 
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
qdd = sym('qdd', [NB, 1], 'real');
qddd = sym('qddd', [NB, 1], 'real');
x_new = [q; qd];
xd_new = [qd; qdd];
xdd_new = [qdd; qddd];
% Using M(.)
N = subs(N, [x, xd, xdd], [x_new, xd_new, xdd_new]);

% This block is related to enforcing dxds = 0 on the borders.
% Create a function that allows us
% to compute qdd, qddd given q, qd, N and the constraint
% that N(.) = 0
if ~isempty(fn_jerk_f)
    fprintf("Solving system to obtain qdd, qddd eqns. \n");
    soln_sys = solve(N, { qdd(:), qddd(:) });
    f_vec_sym = sym(zeros(2*NB, 1));
    soln_names = fieldnames(soln_sys);
    for ii = 1 : 2 * NB
        f_vec_sym(ii) = soln_sys.(soln_names{ii});
    end
    % make a function that solves for qdd, qddd given q, qd such that
    % N(q, qd, qdd, qddd) = 0
    % fn_solve_jerk
    fp_solve_jerk = pwd + "/+aghf/+sym_generated/" + fn_solve_jerk;
    matlabFunction(f_vec_sym, "Vars", {q, qd, u_max_mag, x_max_mag}, ...
        "File", fp_solve_jerk);
end

if ~isempty(fn_jerk_A) && ~isempty(fn_jerk_f)
    % Make a variation using jacobian, probably only works when there are 
    % no constraints
    % f_jerk = A_cons * [qdd; qddd]
    % fn_jerk_A, fn_jerk_f
    A_cons = jacobian(N, [qdd; qddd]);
    f_jerk = subs(N, [qdd; qddd], zeros(2*NB, 1));
    fp_jerk_A = pwd + "/+aghf/+sym_generated/" + fn_jerk_A;
    fp_jerk_f = pwd + "/+aghf/+sym_generated/" + fn_jerk_f;
    matlabFunction(A_cons, "Vars", {q, qd}, "File", fp_jerk_A);
    matlabFunction(f_jerk, "Vars", {q, qd}, "File", fp_jerk_f);
end


% Reshaping so vectorization is easier
N = reshape(N, [1, NB]);





% q(1), ... q(NB),
% qd(1), ... qd(NB),
% qdd(1), ... qdd(NB)
% qddd(1), ... qddd(NB),
% u_max_mag(1) ... u_max_mag(NB)
% x_max_mag(1) ... x_max_mag(NB)

% vars_N = cell(1, 5 * NB + 2 * NB);
% vars_barr = cell(1, 4*NB + 2*NB);
% vars_u_real = cell(1, 3 * NB);
% vars_barr_control = cell(1, 4*NB);
% vars_barr_states = cell(1, 3*NB + 2*NB);
vars_N = {};
vars_barr = {};
vars_u_real = {};
vars_barr_control = {};
vars_barr_states = {};

% q
for ii = 1 : NB
    vars_N{1, end+1} = q(ii);
    vars_barr{1, end+1} = q(ii);
    vars_u_real{1, end+1} = q(ii);
    vars_barr_control{1, end+1} = q(ii);
    vars_barr_states{1, end+1} = q(ii);
end
% qd
for ii = 1 : NB
    vars_N{1, end+1} = qd(ii);
    vars_barr{1, end+1} = qd(ii);
    vars_u_real{1, end+1} = qd(ii);
    vars_barr_control{1, end+1} = qd(ii);
    vars_barr_states{1, end+1} = qd(ii);
end
% qdd
for ii = 1 : NB
    vars_N{1, end+1} = qdd(ii);
    vars_barr{1, end+1} = qdd(ii);
    vars_u_real{1, end+1} = qdd(ii);
    vars_barr_control{1, end+1} = qdd(ii);
    vars_barr_states{1, end+1} = qdd(ii);
end
% qddd
for ii = 1 : NB
    vars_N{1, end+1} = qddd(ii);
end
% umax
for ii = 1 : NB
    vars_N{1, end+1} = u_max_mag(ii);
    vars_barr{1, end+1} = u_max_mag(ii);
    vars_barr_control{1, end+1} = u_max_mag(ii);
end
% x_max
for ii = 1 : 2 * NB
    vars_N{1, end+1} = x_max_mag(ii);
    vars_barr{1, end+1} = x_max_mag(ii);
    vars_barr_states{1, end+1} = x_max_mag(ii);
end

% make a function from N
fp_N = pwd + "/+aghf/+sym_generated/" + fn_N;
fp_u_real = pwd + "/+aghf/+sym_generated/" + fn_u_real;
fp_barr_control = pwd + "/+aghf/+sym_generated/" + fn_barr_control;
fp_barr_states = pwd + "/+aghf/+sym_generated/" + fn_barr_states;
fp_barr = pwd + "/+aghf/+sym_generated/" + fn_barr;


matlabFunction(N, "Vars", vars_N, "File", fp_N);

% make a function to extract the control signal
u_real = subs(u_real, [x, xd, xdd], [x_new, xd_new, xdd_new]);
u_real = reshape(u_real, [1, Nact]); % so that it can be vectorized
matlabFunction(u_real, "Vars", vars_u_real, 'File', fp_u_real);

% make a function of barrier function(sum of multiple barriers)
barr = subs(barr, [x, xd, xdd], [x_new, xd_new, xdd_new]);
matlabFunction(barr, "Vars", vars_barr, "File", fp_barr);


% make a function for the barrier of the control signal
barr_control = subs(barr_control, [x, xd, xdd], [x_new, xd_new, xdd_new]);
matlabFunction(barr_control, "Vars", vars_barr_control, 'File', fp_barr_control);

% make a function for the barrier of the states
barr_states = subs(barr_states, [x, xd, xdd], [x_new, xd_new, xdd_new]);
matlabFunction(barr_states, "Vars", vars_barr_states, 'File', fp_barr_states);
end


















