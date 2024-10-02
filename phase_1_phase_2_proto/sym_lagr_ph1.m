function sym_lagr_ph1(NB, folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, n_obstacles, ...
    act_fn)

% phase 1: just focus on collision avoidance
% fk_fn: lambda, R^N -> R^3
% act_fn: is a lambda : R -> R

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
syms k real 
syms scaling real

obstacle_matrix = sym('o', [n_obstacles, 4]);

% First change, we set the component of G that corresponds to u^2 to 0
G_diag = blkdiag( diag( k *ones(NB, 1) ), diag( zeros( NB, 1 ) ) );
D_s = mass_func(1, 1, x_s(1 : NB));
Ce_s = cor_func(1, 1, x_s(1 : NB), x_s(NB + 1 : 2 * NB));
g_s = gravity_func(1, 1, x_s(1 : NB));
C_s = Ce_s * x_s(NB + 1 : 2 * NB) + g_s;

Fd = scaling .* simplify([x_s((NB+1):end); D_s\(-C_s)]);
F_bar_inv = blkdiag(eye(NB), (1/scaling) .* D_s);
G = F_bar_inv' * G_diag * F_bar_inv;

L = (xd_s - Fd) .' * G * ( xd_s - Fd);

% Now we compute the lagrangian portion that corresponds to the barrier/penalty on being
% inside an obstacles.
q_s = x_s(1 : NB, 1);
fk_val = fk_fn( q_s ); % Note: we will extend this to handle multiple fks, i.e, different frames
barr_val = 0;
for ii = 1 : n_obstacles
    obs_pos = obstacle_matrix(ii, 1 : 3).';
    obs_rad = obstacle_matrix(ii, 4);
    dist = norm(obs_pos - fk_val);
    barr_val = barr_val + act_fn( dist );
end

% Sum up the two lagrangians to get the total lagrangian
L_prime = L + barr_val;

% Compute the partials for phase 1 ()
pLprime_px = jacobian(L_prime, x_s).';
% Ginv_pL_px = G_inv * pL_px;
pLprime_pxd = jacobian(L_prime, xd_s).';

% store the phase one derivatives.
fp = string(folder_sym) + "/" + "dL_dx_ph1_" + string(NB) + "link_arm_cm";
matlabFunction(pL_px, 'File', fp, 'Vars', {x_s, xd_s, k, scaling});

fp = string(folder_sym) + "/" + "dL_dxd_ph1_" + string(NB) + "link_arm_cm";
matlabFunction(pL_pxd, 'File', fp, 'Vars', {x_s, xd_s, k, scaling});

end