% We expect a linear realtionship between {q1dot, q2dot} and {q1, q2}
% in M(.). This allows for a simplification.
% dx/ds = k * M(x, xdot) + N(x, xdot) + 1/k * T(x, xdot)
clc;
clear all;
close all;

NB = 2;
Nact = 2;
m_v = 1;
g_v = 9.8;
l_v = 1;
k_sym = sym('k_sym', [1, 1], 'real');

% symbolics
% q = sym('q', [NB, 1], 'real');
% qd = sym('qd', [NB, 1], 'real');
% x = [q; qd];

x = sym('x', [2*NB, 1], 'real');
xd = sym('xd', [2*NB, 1], 'real');
xdd = sym('xdd', [2*NB, 1], 'real');
xddd = sym('xddd', [2*NB, 1], 'real');

q = x(1 : NB);
qd = x(NB + 1 : 2 * NB); 
M = mass_func(m_v, l_v, q);
C = cor_func(m_v, l_v, q, qd);
g = gravity_func(m_v, l_v, q);

% Matrices for the unaugmented version
F_bar_inv = blkdiag(eye(NB), M);
D = diag([k_sym * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;

if isa(M, 'sym')
    D_inv = simplify(inv(M));
else
    D_inv = inv(M);
end

F_d = [qd; -D_inv * (C * qd + g)];
L = (xd - F_d)' * G * (xd - F_d) * 0.5;

% Partials of the lagrangian
pL_px = sym('pL_px', [2*NB, 1], 'real');
pL_pxd = sym('pL_pxd', [2*NB, 1], 'real'); % this can also be computed by hand...
for ii = 1 : 2 * NB
    pL_px(ii) = diff(L, x(ii));
    pL_pxd(ii) = diff(L, xd(ii));
end
pL_px = simplify(pL_px);
pL_pxd = simplify(pL_pxd);

%%
% replace symbols by functions (hard coded for the double pendulum)

% syms q1(t) q2(t);
% syms qd1(t) qd2(t);
% syms qdd1(t) qdd2(t);
% syms qddd1(t) qddd2(t);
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
dt_pL_pxd_f = diff(pL_pxd_f); % derivative with respect to time
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars );


%% now for the rhs of the aghf equation without any d/dt

% G_inv = simplify(inv(G));
rhs = dt_pL_pxd - pL_px;
p1 = dt_pL_pxd;
p2 = -pL_px;
rhs = simplify(rhs, 'Steps', 100);

%% now we obtain M, N and T

% here I make some assumptions based on the math I did by hand
% 1. p1 will be a 100% nate, which is verified by noting that
% p1_k, p1_inv are all zeros.
[p1_k, p1_inv, p1_free] = get_linear_coefficient(p1, k_sym);
%%
% 2. The first two components of - pL_px
% do not involve k_sym at all. Thus, when multiplied by G_inv
% (whose first two diagonal components are 1/k) become a pure T(troy).
% Thus, we ignore these first two components.
% The last two components of - (G_inv * pL_px) involve k_sym and 
% thus we have to extract the different parts
% G_inv = [1/k, 0,   0, 0
%          0    1/k, 0, 0
%          0    0 ,  v1, v2
%          0    0,   v3 v4
% Thus, we can set the first two components of - (G_inv * pL_px) 
% to 0 because they would become a T(.).
% p2_simpl = p2;
% p2_simpl(1 : 2) = 0.0;

[p2_k, p2_inv, p2_free] = get_linear_coefficient(p2, k_sym);

%% Form M and N
M = p1_k + p2_k;
N = p1_free + p2_free;
% hard coded replacement using M(.)
N = subs(N, [xdd(1), xdd(2), xd(1), xd(2)], [xd(3), xd(4), x(3), x(4)]);
N = simplify(N, 'Steps', 100);
% make symbolic substitutions to make things simpler

%%


%% generate a simplified N(.)
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
qdd = sym('qdd', [NB, 1], 'real');
qddd = sym('qddd', [NB, 1], 'real');
x_new = [q; qd];
xd_new = [qd; qdd];
xdd_new = [qdd; qddd];
N = subs(N, [x, xd, xdd], [x_new, xd_new, xdd_new]);
N = simplify(N, 'Steps', 100);
%%
N = reshape(N, [1, 4]); % so I will be easier to handle the function
% when the inputs are vectors
% N_func = matlabFunction(N, "Vars", {q, qd, qdd, qddd});
% N1 = N(1);
% N2 = N(2);
% N1_func = matlabFunction(N1, "Vars", {q(1), q(2), qd(1), qd(2), ...
%     qdd(1), qdd(2), qddd(1), qddd(2)});
N_func = matlabFunction(N, "Vars", {q(1), q(2), qd(1), qd(2), ...
    qdd(1), qdd(2), qddd(1), qddd(2)}, "File", "N_func_simpified.m");
%%
% testing that N_func works as I expect
N_samples = 10;
q1 = rand(N_samples, 1);
q2 = rand(N_samples, 1);
qd1 = rand(N_samples, 1);
qd2 = rand(N_samples, 1);
qdd1 = rand(N_samples, 1);
qdd2 = rand(N_samples, 1);
qddd1 = rand(N_samples, 1);
qddd2 = rand(N_samples, 1);

res = N1_func(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
res_all = N_func(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2);
%% helper functions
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















