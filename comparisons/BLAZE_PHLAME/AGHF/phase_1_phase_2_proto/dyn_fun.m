function dxdt = dyn_fun(mass_fn, cor_fn, gravity_fn, x, m, l)
% 0 control signal for now
mass_fun = str2func(mass_fn);
cor_fun = str2func(cor_fn);
gravity_fun = str2func(gravity_fn);

q = x(1 : 2);
qd = x(3 : 4);

M_mat = mass_fun(m, l, q);
C_mat = cor_fun(m, l, q, qd);
G_mat = gravity_fun(m, l, q);

qdd = M_mat \ (- C_mat * qd - G_mat);

dxdt = [qd; qdd];

end