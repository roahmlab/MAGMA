% We verify that for the equation dx(t, s) / ds = k M(.) + N(.) + 1/k T(.)
% M(.) = 0 for a feasible trajectory
% To evaluate the RHS we will use the formulas that we derived explicitly
% for the singlue pendulum.
% What was described wil lbe done for the continuous M(.) and the discretize
% version of M(.), which we call M_d

% Symbols will be x and xdot
u = sym('u', [Nact, 1], 'real');
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
syms k mass l real;
% x = [q; qd];
% xd = sym('xd', [2*NB, 1], 'real');

% Functions for dynamics
mass_fn = "D_1link_Ac_sg";
cor_fn = "C_1link_Ac_sg";
gravity_fn = "G_1link_Ac_sg";

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn)); % has to be multiplied by qdot
gravity_func = str2func(string(gravity_fn));

M = mass_func(mass, l, q);
C = cor_func(mass, l, q, qd);
g = gravity_func(mass, l, q);

%% Explicit version test(explicitly satisfied)
n = 1;
m = 1;
mass_v = 1;
l_v = 1;
k_v = 1;
q_v = rand([n, 1]);
qd_v = rand([n, 1]);
u_v = rand([m, 1]);

M_v = mass_func(mass_v, l_v, q_v);
C_v = cor_func(mass_v, l_v, q_v, qd_v);
g_v = gravity_func(mass_v, l_v, q_v);

qdd_v = -inv(M_v) * (C_v * qd_v + g_v - u_v);
x_v = [q_v; qd_v];
xd_v = [qd_v; qdd_v];
norm(get_M_explicit(mass_v, l_v, x_v, qd_v))

%% Explicit discretized version
T = 1.0;
N_t = 100;
X0_v = [-pi/2; 0];
Xf_v = [0; 0];
nx = 2 * n;
nu = m;

xi_s = sym('x_ini', [nx, 1], 'real');
xf_s = sym('x_fin', [nx, 1], 'real');
syms k h 'real';
x_matrix = sym('x_mat', [nx, N_t - 2], 'real');
x_matrix = [xi_s, x_matrix, xf_s];

M_d = sym(zeros([nx, N_t]));
N_d = sym(zeros([nx, N_t]));

% discrete versions of M and N
% discretized over time
for ii = 2 : size(x_matrix, 2) - 1
    printf("Constructing `M_d` and `N_d` \t ii: %d \n", ii);
    x_curr = x_matrix(:, ii);
    x_plus = x_matrix(:, ii + 1);
    x_minus = x_matrix(:, ii - 1);
    
    xd = (x_plus - x_min) / h;
    % for second order I will use central difference
    % https://en.wikipedia.org/wiki/Finite_difference
    xdd = (x_plus - 2 * x_curr + x_minus) / (h^2);



end




%% Helper functions
function M = get_M_explicit(m, l, x, xd)
    M = [
        0;
        ( (1)/(m^2 * l^4) ) * (xd(1) - x(2));
    ];
end

function N = get_N_explicit(l, x, xd, xdd)
    N = [
        xdd(1) - xd(2);
        xdd(2) - (1/l) * (g * sin(x(1)) * xd(1));
    ];
end