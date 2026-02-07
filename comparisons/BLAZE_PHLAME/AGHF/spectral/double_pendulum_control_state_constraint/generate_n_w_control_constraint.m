clear; close all; clc;

NB = 2; % Number of bodies, for the double pendulum it is 2
Nact = 2; % Number of actuators, 2 for the fully actuated double pendulum
m_v = 1; % mass
g_v = 9.8; % gravity constant
l_v = 1; % length of the pendulums
k_sym = sym('k_sym', [1, 1], 'real'); % k of the riemmanian metric

% the obstacles will be symbols
u_max_mag = sym('u_max', [Nact, 1], 'real');
% for the states [q; qd]
x_max_mag = sym('x_max', [2 * NB, 1], 'real');

% symbols
x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
xddd = sym('xddd', [2*NB, 1], 'real');
q = x(1 : NB);
qd = x(NB + 1 : 2 * NB); 

% symbolic barrier for control
[~, u_real] = extract_point_control(x, xd, NB, @mass_func, @cor_func, @gravity_func, l_v, m_v);

barr_control = control_constraint_bf(u_max_mag, u_real); % the barrier function
barr_states = control_constraint_bf(x_max_mag, x);
barr = barr_control + barr_states;

%% symbolic dynamics
M = mass_func(m_v, l_v, q);
C = cor_func(m_v, l_v, q, qd);
g = gravity_func(m_v, l_v, q);
F_bar_inv = blkdiag(eye(NB), M);
D = diag([k_sym * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
% compute inverse of inertia matrix
if isa(M, 'sym')
    D_inv = simplify(inv(M), 'Steps', 100);
else
    D_inv = inv(M);
end

% Lagrangian
F_d = [qd; -D_inv * (C * qd + g)];
L = barr * (xd - F_d)' * G * (xd - F_d);

% Partials of the lagrangian
pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real'); % this can also be computed by hand...
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end
% pL_px = simplify(pL_px);
% pL_pxd = simplify(pL_pxd);

%
% now we want to d/dt of pL_pxd
% for that we replace the symbols by functions of time
syms t 'real';
syms x1(t) x2(t) x3(t) x4(t);
syms xd1(t) xd2(t) xd3(t) xd4(t);
syms xdd1(t) xdd2(t) xdd3(t) xdd4(t);

assumeAlso([x1(t) x2(t) x3(t) x4(t)], 'real')
assumeAlso([xd1(t) xd2(t) xd3(t) xd4(t)], 'real')
assumeAlso([xdd1(t) xdd2(t) xdd3(t) xdd4(t)], 'real')


x_f = [x1(t); x2(t); x3(t); x4(t)];
xd_f = [xd1(t); xd2(t); xd3(t); xd4(t)];
xdd_f = [xdd1(t); xdd2(t); xdd3(t); xdd4(t)];

diff_vars = [ 
    diff(x1(t), t);
    diff(x2(t), t);
    diff(x3(t), t);
    diff(x4(t), t);
    diff(xd1(t), t);
    diff(xd2(t), t);
    diff(xd3(t), t);
    diff(xd4(t), t);
    x_f;
    xd_f;
    xdd_f;
];

new_vars = [
    xd(1);
    xd(2);
    xd(3);
    xd(4);
    xdd(1);
    xdd(2);
    xdd(3);
    xdd(4);
    x;
    xd;
    xdd;
];

% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_pxd_f = subs(pL_pxd, [x; xd], [x_f; xd_f]);
dt_pL_pxd_f = diff(pL_pxd_f, t); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars );

% now we form the rhs of the AGHF
G_inv = simplify(inv(G), 'Steps', 100);

% rhs = simplify(G_inv * dt_pL_pxd - (G_inv * pL_px), 'Steps', 100);
% p1 = simplify(G_inv * dt_pL_pxd, 'Steps', 100);
% p2 = simplify(- (G_inv * pL_px), 'Steps', 100);
p1 = G_inv * dt_pL_pxd;
p2 = - (G_inv * pL_px);

%%  Obtaining N and M

[p1_k, p1_inv, p1_free] = get_linear_coefficient(p1, k_sym);
% I checked manually that p1_k is M(.) [michael], so I can safely ignore it
% p1_inv is all 0
% Manually
% Because of M(.) p1_free(1) = p1_free(2) = 0

% I manually check that in p1_free(3) and p1_free(4)
% the terms that are multiplied by k go to zero
% due to M(.). Thus, I can safely substitue k with 0
% for p1_free(3: 4);
p1_free( 3 : 4 ) = subs(p1_free( 3 : 4), k_sym, 0);
%%
p2_simpl = p2;
p2_simpl(1 : 2) = 0.0;
[p2_k, p2_inv, p2_free] = get_linear_coefficient(p2_simpl, k_sym);
% p2_k(3), p2_k(4) are M(ichael)
% p2_inv are all zeros
%
%%
% with p2_free the same as p1_free happens
% so it is safe to replace k with 0.
p2_free = subs(p2_free, k_sym, 0);

%%
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
qdd = sym('qdd', [NB, 1], 'real');
qddd = sym('qddd', [NB, 1], 'real');
x_new = [q; qd];
xd_new = [qd; qdd];
xdd_new = [qdd; qddd];
N = p1_free(3:4) + p2_free(3:4);
N = subs(N, [x, xd, xdd], [x_new, xd_new, xdd_new]);

%%
N = reshape(N, [1, 2]); % so I will be easier to handle the function
N_func = matlabFunction(N, "Vars", {q(1), q(2), qd(1), qd(2),...
    qdd(1), qdd(2), qddd(1), qddd(2), u_max_mag(1), u_max_mag(2), ...
    x_max_mag(1), x_max_mag(2), x_max_mag(3), x_max_mag(4),...
    }, "File", "N_w_control_state.m");

%% make a symbolic a version of the barrier function
barr = subs(barr, [x, xd, xdd], [x_new, xd_new, xdd_new]);
barr_func = matlabFunction(barr, "Vars", {q(1), q(2), qd(1), qd(2),...
    qdd(1), qdd(2), u_max_mag(1), u_max_mag(2), ...
    x_max_mag(1), x_max_mag(2), x_max_mag(3), x_max_mag(4)}, "File", "barr_func.m");

%% make a symbolic version to obtain from q, qd, qdd
u_real = subs(u_real, [x, xd, xdd], [x_new, xd_new, xdd_new]);
u_real = reshape(u_real, [1, 2]); % so that it can be vectorized
u_real_func = matlabFunction(u_real, "Vars", {q(1), q(2), qd(1), qd(2),...
    qdd(1), qdd(2)}, "File", "get_u_real.m");

%% make a symbolic version for the barrier function for controls
barr_control = subs(barr_control, [x, xd, xdd], [x_new, xd_new, xdd_new]);
matlabFunction(barr_control, "Vars", {q(1), q(2), qd(1), qd(2),...
    qdd(1), qdd(2), u_max_mag(1), u_max_mag(2)}, "File", "barr_func_control.m");

%% make a symbolic version for the barrier function for states
barr_states = subs(barr_states, [x, xd, xdd], [x_new, xd_new, xdd_new]);
matlabFunction(barr_states, "Vars", {q(1), q(2), qd(1), qd(2),...
    qdd(1), qdd(2), x_max_mag(1), x_max_mag(2), ...
    x_max_mag(3), x_max_mag(4)}, "File", "barr_func_states.m");

% barr_control
% barr_states

%%
function [part_k, part_inv, part_free] = get_linear_coefficient(expr, w)
    % This fails when the symbolic expression is too complicated and has
    % terms of the form 1/w.
    % expr: a symbolic vector
    % w: a symbolic variable
    part_k = jacobian(expr, w);
    fprintf("a1\n");
    
    syms inv_w
    expr_inv = subs(expr, 1/w, inv_w);
    part_inv = jacobian(expr_inv, inv_w);
    fprintf("a2\n");

    part_extra = part_k * w + part_inv * (1/w);
    part_free = expr - part_extra;
    
    % part_k = simplify(part_k, 'Steps', 100);
    % part_inv = simplify(part_inv, 'Steps', 100);
    % part_free = simplify(expand(part_free), 'Steps', 100);

    % part_k = simplify(part_k); % UNCOMMENT THIS?

    fprintf("a3\n");
    % part_inv = simplify(part_inv);
    fprintf("a4\n");
    % part_free = simplify(expand(part_free));

    fprintf("a5\n");
    % part_free = expand(part_free);
    fprintf("a6\n");
    
    % make sure things went as planned: i.e, all the parts
    % do not have w. If this goes wrong then w is not linear or 1/w
    % if any(has(part_k, w))
    %     error('Error: The variable %s is present in the part_k.', char(w));
    % end
    % 
    % if any(has(part_inv, w))
    %     error('Error: The variable %s is present in the part_inv.', char(w));
    % end
    % 
    % if any(has(part_free, w))
    %     error('Error: The variable %s is present in the part_free.', char(w));
    % end    

end
































