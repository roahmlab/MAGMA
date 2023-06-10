% the goal is to compare the lagrangian obtained by my function (which
% was obtained analytically) and the one obtained symbolically by Challen.
clc; clear; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();

% using Challen's
u_s = sym('u',[1,1],'real');
yd_s = sym('yd',[3,1],'real');
q_s = sym('q',[1,1],'real');
qd_s = sym('qd',[1,1],'real');
syms k_s m_s l_s real
s_sym = [u_s; yd_s; q_s; qd_s; k_s; m_s; l_s];
dL_dy = get_pL_pY_ch(u_s, yd_s, q_s, qd_s, k_s, m_s, l_s);

u = rand([1, 1]);
yd = rand([3, 1]);

q = rand([1, 1]);
% qd = rand([1, 1]);
qd = yd(1);
k = rand([1, 1]);
% m = rand([1, 1]);
l = 1;
m = 1;
% l = rand([1, 1]);

r_sym = [u; yd; q; qd; k; m; l];

dL_dy_ch = double(subs(dL_dy, s_sym, r_sym));

%%
% now using my function
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";
model = create_model_from_urdf(urdf_filename);
n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);
qdd = yd(2);
ud = yd(3);

G = diag([k k 1]); %Riemmannian Metric
[M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);
pL_py = s_aghf.get_pL_py(M, C, dM_dq, dC_dx, n, m_dim, B, ...
    qd, qdd, u, ud, G);

%%
dL_dy_ch
pL_py
norm(dL_dy_ch(2) - pL_py(2))
%%
function dL_dy = get_pL_pY_ch(u, yd, q, qd, k, m, l)
    M=D_1link_Ac(m,l,q);
    C=C_1link_Ac(m,l,q,qd);
    g=G_1link_Ac(m,l,q); %gravity vector
    qdd = M\(u-C*qd-g);

    Fc = eye(2);
    
    G = diag([k k 1]); %Riemmannian Metric
    
    Fd = [qd;
          qdd;
          zeros(1,1)];
    
    F_bar = eye(6);
    
    L = (yd - Fd)'*G*(yd - Fd);
    
    dL_dyd = G*(yd - Fd);
    
    dL_dy = simplify(jacobian(L,[q;qd;u])');    
end