
urdf_filename = '/home/cesarramos/repos/DRD/urdf/kinova.urdf';

model = create_model_from_urdf(urdf_filename);
s_aghf = makefuns_aghf();
n = model.NB;
m = n;
m_dim = m;
B = eye(n);

q = rand([n, 1]);
qd = rand([n, 1]);
qdd = rand([n, 1]);
u = rand([m, 1]);
ud = rand([m, 1]);
lambda = 1;
G = eye(2*n+m_dim, 2*n+m_dim);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;
y_dot = [qd; qdd; ud];

[M, C, dM_dq, dC_dx] = differentiate_FDcrb(model, q, qd);

tic
pL_py = s_aghf.get_pL_py(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot);
toc

tic
pL_py_ein = s_aghf.get_pL_py_ein(M, C, dM_dq, dC_dx, n, m, B, qd, qdd, u, ud, G, y_dot);
toc