% We "showed" that the RHS of aghf can be expressed as follows:
% dx/ds = k * M(x, xdot) + N(x, xdot) + 1/k * T(x, xdot)
% in this script we obtain N
% addpath('/home/enninful/Desktop/Mich_PhD/AGHF/aghf_c/urdf_aghf/n_link/sym_generated')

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
H = D_2link_Ac_cm(m_v, l_v, q);
C = C_2link_Ac_cm(m_v, l_v, q, qd);
g = G_2link_Ac_cm(m_v, l_v, q);
F_bar_inv = blkdiag(eye(NB), H);
D = diag([k_sym * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G = F_bar_inv * D * F_bar_inv;
% compute inverse of inertia matrix
if isa(H, 'sym')
    D_inv = simplify(inv(H), 'Steps', 100);
else
    D_inv = inv(H);
end

% Lagrangian
F_d = [qd; -D_inv * (C * qd + g)];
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
dt_pL_pxd_f = diff(pL_pxd_f); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars );

%% Additional computations to verify new N&M formulation

%compute D_dot to see which parts need x3, x4 and which parts need xd1, xd2
H_t = subs(H,x,x_f);
H_dot_t = diff(H_t,t);
H_dot_sym = subs(H_dot_t,diff_vars,new_vars);
H_dot_ana = diff(H,x(1))*xd(1) + diff(H,x(2))*xd(2);

%compute C_dot to see which parts need x3, x4 and which parts need xd1, xd2
Cbar = C*qd+g;
C_t = subs(Cbar,x,x_f);
C_dot_t = diff(C_t,t);
C_dot_sym = subs(C_dot_t,diff_vars,new_vars);
C_dot_ana = diff(Cbar,x(1))*xd(1) + diff(Cbar,x(2))*xd(2) +...
            diff(Cbar,x(3))*xd(3) + diff(Cbar,x(4))*xd(4);

C_dot_ana2 = jacobian(Cbar,x)*xd;





%%
% now we form the rhs of the AGHF
G_inv = simplify(inv(G), 'Steps', 100);
% rhs = simplify(G_inv * dt_pL_pxd - (G_inv * pL_px), 'Steps', 100);
p1 = simplify(G_inv * dt_pL_pxd, 'Steps', 100);
p2 = simplify(- (G_inv * pL_px), 'Steps', 100);

%% Now we obtain M, N in a "smart" way


% here I make some assumptions based on the math I did by hand
% 1. p1 will be a 100% nate, which is verified by noting that
% p1_k, p1_inv are all zeros.
[p1_k, p1_inv, p1_free] = get_linear_coefficient(p1, k_sym);
% 2. The first 2*NB - Nact components of - (G_inv * pL_px) 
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

p2_simpl = p2;
p2_simpl(1 : 2) = 0.0;
[p2_k, p2_inv, p2_free] = get_linear_coefficient(p2_simpl, k_sym);

%% Form M and N
M = p1_k + p2_k;
N = p1_free + p2_free;
N = simplify(N(3:4), 'Steps', 100);
N_Ginv_d_dt_dL_dxd = p1_free(3:4);
N_p2p3p4 = p2_free(3:4);

% generate a simplified N(.)
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
qdd = sym('qdd', [NB, 1], 'real');
qddd = sym('qddd', [NB, 1], 'real');
x_new = [q; qd];
xd_new = [qd; qdd];
xdd_new = [qdd; qddd];
N = subs(N, [x, xd, xdd], [x_new, xd_new, xdd_new]);
N_Ginv_d_dt_dL_dxd = subs(N_Ginv_d_dt_dL_dxd, [x, xd, xdd], [x_new, xd_new, xdd_new]);
N_p2p3p4 = subs(N_p2p3p4, [x, xd, xdd], [x_new, xd_new, xdd_new]);

N = simplify(N, 'Steps', 100);
N_Ginv_d_dt_dL_dxd = simplify(N_Ginv_d_dt_dL_dxd, 'Steps', 100);
N_p2p3p4 = simplify(N_p2p3p4, 'Steps', 100);

N = reshape(N, [1, 2]); % so I will be easier to handle the function
N_Ginv_d_dt_dL_dxd = reshape(N_Ginv_d_dt_dL_dxd, [1, 2]);
N_p2p3p4 = reshape(N_p2p3p4, [1, 2]);

%% Save functions
% N_func = matlabFunction(N, "Vars", {q(1), q(2), qd(1), qd(2), ...
%     qdd(1), qdd(2), qddd(1), qddd(2)}, "File", "N_func.m");
% 
% N_Ginv_d_dt_dL_dxd = matlabFunction(N_Ginv_d_dt_dL_dxd, "Vars", {q(1), q(2), qd(1), qd(2), ...
%     qdd(1), qdd(2), qddd(1), qddd(2)}, "File", "N_Ginv_d_dt_dL_dxd_func.m");
% 
% N_p2p3p4 = matlabFunction(N_p2p3p4, "Vars", {q(1), q(2), qd(1), qd(2), ...
%     qdd(1), qdd(2), qddd(1), qddd(2)}, "File", "N_p2p3p4_func.m");

%% Do component by component analysis

%generate D_dot
H_ft = subs(H, [x; xd], [x_f; xd_f]);
H_dot = zeros(NB,NB);

H_dot_sym = diff(H_ft,t);
H_dot_sym = subs(H_dot_sym, diff_vars, new_vars );
H_dot_sym = subs(H_dot_sym,[x(1:NB),xd(1:NB)],[q,qd]);

for i = 1:NB
    H_dot_i = diff(H,x(i))*xd(i);
    H_dot = H_dot + H_dot_i;
end

%generate Cbar_dot
Cbar = C*x(3:4) + g;
Cbar_an = Cbar;
Cbar = subs(Cbar, [x; xd], [x_f; xd_f]);
Cbar_dot = diff(Cbar,t)
Cbar_dot = subs(Cbar_dot,diff_vars,new_vars)
Cbar_dot = subs(Cbar_dot,[x(1:NB),x(NB+1:2*NB),xd(1:NB),xd(NB+1:2*NB)],[q,qd,qd,qdd])

%%
% Cbar_an_q = subs(Cbar_an,
% dC_dq = diff(Cbar_an,t)

%%

D_dot_sym = matlabFunction(H_dot_sym, "Vars", {q,qd}, "File", "D_dot_sym_func.m");
Cbar_dot_sym = matlabFunction(Cbar_dot, "Vars", {q,qd,qdd}, "File", "Cbar_dot_sym_func.m");

%% verify that Cbar_dot obtained analytically matches the symbolic derivative

% dCdq = 
% Cbar_dot_an = 


%%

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































































