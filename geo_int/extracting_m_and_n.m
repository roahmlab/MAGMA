% The idea is to validate that M(.) = 0 and N(.) = 0
% for any feasible trajectory.


% constants
FP_BASE = '/home/cesarramos/repos/AGHF';
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";
NB = 2;
Nact = 2;
T = 1.0;
Y0 = [-pi/2; 0; 0; 0; 0; 0];
Yf = [0; 0; 0; 0; 0; 0];
Nt = 20;
Ns = 200;
mass = 1;
l = 1;
tol_pde = 1e-2;
folder_sym = 'sym_generated';
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm';
sel_mode = "symbolic";
smax = 10000;
k = 5e6;
k_num = k;

% Initialize aghf
aghf = aghf_method(NB, Nact, T, Y0, Yf, Nt, Ns, smax, k, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);

% we get a pair of symbolic functions: dC_dx, dM_dq
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
x = [q; qd];
M_sym = aghf.mass_func(aghf.mass, aghf.l, q);
C_sym = aghf.cor_func(aghf.mass, aghf.l, q, qd);
dM_dq = sym(zeros(NB, NB, NB));
for ii = 1 : NB
    dM_dq(:, :, ii) = diff(M_sym, q(ii));
end
dC_dx = jacobian(C_sym * qd, x);

dM_dq_func = matlabFunction(dM_dq, "Vars", {q});
dC_dx_func = matlabFunction(dC_dx, "Vars", {q, qd});

% now we generate state value `y` at an arbirtary time instant
% y = [q, qd, u]
q_v = rand(NB, 1);
qd_v = rand(NB, 1);
u_v = 2 * rand(Nact, 1);
y = [q_v; qd_v; u_v];

% obtain Z and F_d
M_value = aghf.mass_func(aghf.mass, aghf.l, q_v);
C_value = aghf.cor_func(aghf.mass, aghf.l, q_v, qd_v) * qd_v;
g_value = aghf.gravity_func(aghf.mass, aghf.l, q_v);
dM_dq_v = dM_dq_func(q_v);
dC_dx_v = dC_dx_func(q_v, qd_v);
[Z, F_d] = aghf.get_Z_F_d(M_value, C_value, dM_dq_v, dC_dx_v, NB, Nact, aghf.B, qd_v, u_v, g_value);

% obtain ydot
qdd_v = M_value \ (aghf.B*u_v - C_value - g_value);
ydot = [qd_v; qdd_v; zeros(Nact, 1)]; % the last zeros might be wrong

% form M ( hard coded for the double pendulum)
M = zeros(2*NB + Nact, 1);
col_value = [F_d(NB+1) - ydot(NB+1); F_d(2*NB) - ydot(2*NB) ];
for ii = 1 : Nact
    M(ii + 2 * NB) = Z(:, 2*NB + ii)' * col_value;
end

% form N (hard coded for the double pendulum)
% we ignore the d/dt (ydot - Fd) since that is zero...
N = zeros(2*NB + Nact, 1);
for ii = 1 : 2 * Nact
    if ii <= Nact
        N(ii, 1) = Z(:, ii)' * col_value;
    else
        N(ii, 1) = (F_d(ii - Nact) - ydot(ii - Nact)) + Z(:, ii)' * col_value;
    end
end
N = -2 * N + (ydot - F_d);
norm(M)
norm(N)

% IT SEEMS LIKE M IS NOT ZERO
% IN MY PAPER, THINK ABOUT DOT PRODUCT, ORTHOGONAL VECTORS, AND WHAT THIS
% ENTAILS

% ALSO, THERE IS SOMETHING FUNDAMENTALLY WRONG WITH MY IMPLEMENTATION
% SINCE YDOT AND F_D are not equal? the first 4 values of both vectors
% should be equal at a valid trajectory
% the acceleration does not match
%% Helper functions

function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    
end


















































































