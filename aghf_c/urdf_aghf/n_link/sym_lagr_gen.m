function sym_lagr_gen(NB, Nact, folder_sym, mass_fn, cor_fn, gravity_fn)
% Input:
% =====
% NB: number of bodies(or links)
% Nact: number of actuated joints
% generate the lagrangian symbolically

% mass_func = str2func(string(folder_sym) + "/" + string(mass_fn));
% cor_func = str2func(string(folder_sym) + "/" + string(cor_fn));
% gravity_func = str2func(string(folder_sym) + "/" + string(gravity_fn));

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));

u = sym('u', [Nact, 1], 'real');
yd = sym('yd', [2*NB + Nact, 1], 'real');
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
syms k m l real % k is lambda in the paper

M = mass_func(m,l,q);
C = cor_func(m,l,q,qd);
g = gravity_func(m,l,q); %gravity vector

qdd = M\(u-C*qd-g);

G =sym(eye(2*NB + Nact, 2 * NB + Nact) );
G(1:2*NB, 1:2*NB) = G(1:2*NB, 1:2*NB) * k; % Riemmanian metric
Fd = [qd;
        qdd;
        sym(zeros(Nact,1))];

L = (yd - Fd)'*G*(yd - Fd);
dL_dy = simplify(jacobian(L,[q; qd; u])');

fp = string(folder_sym) + "/" + "dL_dy_" + string(Nact) + "link_arm_sg";
matlabFunction(dL_dy,'File',fp, 'Vars',{q,qd,u,yd,k,l,m});

% Now construct the partials corresponding to the G_i version
x = [q; qd];
xd = sym('xd', [2*NB, 1], 'real');

F_bar_inv = blkdiag(eye(NB), M);
K = diag([k * ones(2*NB - Nact, 1); ones(Nact, 1)]);
G_2 = F_bar_inv * K * F_bar_inv;
Dinv = simplify(M^(-1));
F_d = [qd; -Dinv*(C*qd + g)];
L_Gi =  (xd - F_d).' * G_2 * (xd - F_d);

pLx = sym('pLx', [2*NB 1], 'real');
pLxd = sym('pLxd', [2*NB 1], 'real');

for i = 1 : 2*NB
    pLx(i) =  diff(L_Gi, x(i));
    pLxd(i) = diff(L_Gi, xd(i));
end

pLx = simplify(pLx);
pLxd = simplify(pLxd);

fp = string(folder_sym) + "/" + "dL_dx_" + string(Nact) + "link_arm_sg_G_i";
matlabFunction(pLx,'File',fp, 'Vars',{q, qd, xd, k, l, m});

fp = string(folder_sym) + "/" + "dL_dxd_" + string(Nact) + "link_arm_sg_G_i";
matlabFunction(pLxd,'File',fp, 'Vars',{q, qd, xd, k, l, m});

end

