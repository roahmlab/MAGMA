% make sure that the pL_pY obtained analytically matches up to one obtained symbolically
% Note: we have checked this before using finite differences
% Now we will do it completely symbolically ...

clc; clear;

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pendulum_v2.urdf';

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
n = model.NB;
m = 2;

B = eye(m);
q = sym('q', [n, 1], 'real');
qd = sym('qd', [n, 1], 'real');
u = sym('u', [m, 1], 'real');
qdd = rand(2, 1);
ud = rand(2, 1);
lambda = 5000;

G = eye(2*n+m, 2*n+m);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;
ydot = [qd; qdd; ud];
[M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);


F_d = sym(zeros(2*n + m, 1));
F_d(1 : n) = qd;
F_d(n + 1 : 2 * n) = M \ (B*u - C);
L = (ydot - F_d).' * G * (ydot - F_d);
y = [q; qd; u];
dL_dy = jacobian(L, y);
%%
% make the substitutions
q_v = rand([n, 1]);
qd_v = rand([n, 1]);
u_v = rand([m, 1]);
v_sub = [q_v; qd_v; u_v];
s_sub = [q; qd; u];
dL_dy_v = double(subs(dL_dy, s_sub, v_sub));

%% now using the analytical way
M_v = double(subs(M, s_sub, v_sub));
C_v = double(subs(C, s_sub, v_sub));
dM_dq_v = double(subs(dM_dq, s_sub, v_sub));
dC_dx_v = double(subs(dC_dx, s_sub, v_sub));

pL_py = s_aghf.get_pL_py(M_v, C_v, dM_dq_v, dC_dx_v, n, m, B, qd_v, qdd, u_v, ud, G);


%%
dL_dy_v - pL_py.'





