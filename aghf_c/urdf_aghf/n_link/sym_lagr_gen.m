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

end

