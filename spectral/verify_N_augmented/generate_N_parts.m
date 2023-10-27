% Everything here is ONLY for the double pendulum
% We "showed" that the RHS of aghf can be expressed as follows:
% dx/ds = k * M(x, xdot) + N(x, xdot) + 1/k * T(x, xdot)
% in this script we obtain N by parts
% dx/ds = G^{-1} * (d/dt (dL/dxd)  - dL/dx )
% L = (xd - Fd)' * G * (xd - Fd)
% L = xd' * G * xd - xd' * G * Fd - Fd' * G * xd + Fd' * G * Fd
% L = xd' * G * xd - 2 * Fd' * G * xd + Fd' * G * Fd
% ...
% dx/ds = G^{-1} * d/dt (dL/dxd) - G^{-1} * dL/dx

% First component, p1, will be G^{-1} * d/dt (dL/dxd)

function [p1_N, p1_N_func, pL_pxd_sym, pL_pxd_func, ...
    dt_pL_pxd_func, p2_N_M_func, p4_N_func, pFd_px_func] = ...
    generate_N_parts(mass_func, cor_func, gravity_func)



NB = 2; % Number of bodies, for the double pendulum it is 2
Nact = 2; % Number of actuators, 2 for the fully actuated double pendulum
m_v = 1; % mass
g_v = 9.8; % gravity constant
l_v = 1; % length of the pendulums
k_sym = sym('k_sym', [1, 1], 'real'); % k of the riemmanian metric

% symbols
x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
xddd = sym('xddd', [2*NB, 1], 'real');
q = x(1 : NB);
qd = x(NB + 1 : 2 * NB); 

% symbolic dynamics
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
% L = (xd - F_d)' * G * (xd - F_d) * 0.5;
L = (xd - F_d)' * G * (xd - F_d);


% Partials of the lagrangian
pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real'); % this can also be computed by hand...
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end
pL_px = simplify(pL_px);
pL_pxd = simplify(pL_pxd);

% now we want to d/dt of pL_pxd
% for that we replace the symbols by functions of time
syms t 'real';
syms x1(t) x2(t) x3(t) x4(t);
syms xd1(t) xd2(t) xd3(t) xd4(t);
syms xdd1(t) xdd2(t) xdd3(t) xdd4(t);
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
dt_pL_pxd_func = matlabFunction(dt_pL_pxd, "Vars", {k_sym, x, xd, xdd});

% now we form the rhs of the AGHF
G_inv = simplify(inv(G), 'Steps', 100);
% rhs = simplify(G_inv * dt_pL_pxd - (G_inv * pL_px), 'Steps', 100);
p1 = simplify(G_inv * dt_pL_pxd, 'Steps', 100);
p2 = simplify(- (G_inv * pL_px), 'Steps', 100);

[p1_k, p1_inv, p1_free] = get_linear_coefficient(p1, k_sym);
p2_simpl = p2;
p2_simpl(1 : 2) = 0.0;
[p2_k, p2_inv, p2_free] = get_linear_coefficient(p2_simpl, k_sym);

% generate a simplified p1, p2
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
qdd = sym('qdd', [NB, 1], 'real');
qddd = sym('qddd', [NB, 1], 'real');
x_new = [q; qd];
xd_new = [qd; qdd];
xdd_new = [qdd; qddd];

p1_N = subs(p1_free, [x, xd, xdd], [x_new, xd_new, xdd_new]);
p1_N = p1_N(3 : 4);
p1_N = simplify(p1_N, 'Steps', 100);
p1_N_func = matlabFunction(p1_N, "Vars", {q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

pL_pxd_sym = subs(pL_pxd, [x, xd, xdd], [x_new, xd_new, xdd_new]);
pL_pxd_func = matlabFunction(pL_pxd_sym, "Vars", {q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

% p2_N_M_func
p2_N_M_sym = -G_inv * jacobian(F_d, x).' * G * F_d;
p2_N_M_sym = simplify(p2_N_M_sym);
p2_N_M_sym = subs(p2_N_M_sym, [x, xd, xdd], [x_new, xd_new, xdd_new]);
p2_N_M_func = matlabFunction(p2_N_M_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

p4_N_sym = 2 * G_inv * jacobian(F_d, x).' * G * xd;
p4_N_sym = simplify(p4_N_sym);
p4_N_sym = subs(p4_N_sym, [x, xd, xdd], [x_new, xd_new, xdd_new]);
p4_N_func = matlabFunction(p4_N_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

% THIS IS HARD CODED FOR THE DOUBLE PENDULUM 
dG_dx_times_xd_sym = diff(G, x(2)) * xd(2);
pre_p5 = (xd.' * dG_dx_times_xd_sym).';
p5_N_M_sym = -G_inv * pre_p5;
p5_N_M_sym = subs(p5_N_M_sym, [x, xd, xdd], [x_new, xd_new, xdd_new]);
p5_N_M_func = matlabFunction(p5_N_M_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

pre_p6 = (F_d.' * dG_dx_times_xd_sym).';
p6_N_M_sym = 2 * G_inv * pre_p6;
p6_N_M_sym = subs(p6_N_M_sym, [x, xd, xdd], [x_new, xd_new, xdd_new]);
p6_N_M_func = matlabFunction(p6_N_M_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

dG_dx_times_Fd_sym = diff(G, x(2)) * F_d(2);
p7_N_M_sym = (F_d .' * dG_dx_times_Fd_sym).';
p7_N_M_sym = subs(p7_N_M_sym, [x, xd, xdd], [x_new, xd_new, xdd_new]);
p7_N_M_func = matlabFunction(p7_N_M_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});

% C_v = C * [x(3); x(4)]; % for double pendulum only
pFd_px_sym = simplify(jacobian(F_d, x));
pFd_px_sym = subs(pFd_px_sym, [x, xd, xdd], [x_new, xd_new, xdd_new]);
pFd_px_func = matlabFunction(pFd_px_sym, "Vars", {k_sym, q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)});
end

function [part_k, part_inv, part_free] = get_linear_coefficient(expr, w)
    % This fails when the symbolic expression is too complicated and has
    % terms of the form 1/w.
    % expr: a symbolic vector
    % w: a symbolic variable
    part_k = jacobian(expr, w);
    
    syms inv_w
    expr_inv = subs(expr, 1/w, inv_w);
    part_inv = jacobian(expr_inv, inv_w);

    part_extra = part_k * w + part_inv * (1/w);
    part_free = expr - part_extra;
    
    part_k = simplify(part_k, 'Steps', 100);
    part_inv = simplify(part_inv, 'Steps', 100);
    part_free = simplify(expand(part_free), 'Steps', 100);
    
    % make sure things went as planned: i.e, all the parts
    % do not have w. If this goes wrong then w is not linear or 1/w
    if any(has(part_k, w))
        error('Error: The variable %s is present in the part_k.', char(w));
    end

    if any(has(part_inv, w))
        error('Error: The variable %s is present in the part_inv.', char(w));
    end

    if any(has(part_free, w))
        error('Error: The variable %s is present in the part_free.', char(w));
    end    

end