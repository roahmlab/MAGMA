% generate the AGHF dynamics for the double pendulum
% with constraints on all the input
% constraints formulation b(x) = k_cons * (g(u)^2) * S(g(u))
% NOTE: this is mostly a copy of
% /AGHF/symbolic_math_AGHF/symbolic_verify_NM_cons.mlx
% ("NM" in the name is a misnomer, it is actually NMT)

close all;

%%
addpath('sym_generated/');

%% Parameters of the dynamical system
NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;

%% Symbolic variables
q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');

umax_s = sym('u_max', [NB, 1], 'real');

% now we want to compute d/dt of pL_pxd
% for that we will create symbols that are functions of time
syms t 'real';
X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));

% Make the symbols functions of time
for ii = 1 : 2 * NB
    X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
    Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
    Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
end

assumeAlso(X_t, 'real')
assumeAlso(Xd_t, 'real')
assumeAlso(Xdd_t, 'real')

% diff_vars contains symbolic variables that will be
% produced when we differentiate pL_pxd by time
diff_vars = [];
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(X_t(ii), t)];
end
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(Xd_t(ii), t)];
end
diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];

% new_vars containts variables that will be used
% to replace diff_vars. For example, diff(x1(t), t)
% will be replaced by xd(1)
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];


%% Generate symbolic componenets of the AGHF equation ( G, Lagrangian, etc )
syms k real
G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));

H_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

H_s = H_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); H_s\(-C_s)]);

F_bar_inv = blkdiag(eye(NB), H_s);
G = F_bar_inv' * G_diag * F_bar_inv;

%% Compute D_dot and C_dot symbolically, get dD_dq and dC_dq along the way
dH_dq = sym(zeros([NB,NB,NB]));
H_dot = sym(zeros([NB,NB]));

for i = 1:length(x_s(1:NB))
    dH_dq(:,:,i) = diff(H_s, x_s(i));
    H_dot = H_dot + dH_dq(:,:,i)*xd_s(i);
end

dC_dxp1 = jacobian(C_s, x_s(1:NB));
dC_dxp2 = jacobian(C_s, x_s(NB+1:2*NB));

C_dot = dC_dxp1*xd_s(1:NB) + dC_dxp2*xd_s(NB+1:2*NB);

%% Build constraint penalty function

syms k_cons
syms step_fun_s
syms SK_s

c = 50; % called "c" in my math notes, shows how closely to the unit step function the function should act k_step

% symbolic and regular step_fun func
S = @(y) 0.5 + 0.5*tanh(c*(y));
S_s = 0.5 + 0.5*tanh(c*(SK_s));

dS_dKS_f = @(KS) 0.5*c*(sech(c*KS)).^2;

% symbolic and regular step_fun func
step_fun = @(tt,tt1) 0.5 + 0.5*tanh(c*(tt-tt1));
step_fun_s = 0.5 + 0.5*tanh(c*(SK_s));

%constraint for upper bound of input constraints
b_s = @(KS) k_cons*(KS).^2 * S(KS);

% calculate dynamics (u):
u_s = H_s * xd_s(NB+1:2*NB) + C_s;

%% building KS and other dependencies
p = 5;
R_i = @(g_i) exp(p*g_i);
KS_f = @(R) (1/p) * log(R);

dRi_dx_p = @(g_i, dgi_dx) exp(p*g_i) * dgi_dx;
dRi_dxd_p = @(g_i, dgi_dxd) exp(p*g_i) * dgi_dxd;

%%% sum_dRi_dx = dR1_dx_dp + dR2_dx_dp
%%% sum_dRi_dxd = dR1_dxd_dp + dR2_dxd_dp
dKS_dx_f = @(R, sum_dRi_dx) (1/R) * sum_dRi_dx;
dKS_dxd_f = @(R, sum_dRi_dxd) (1/R) * sum_dRi_dxd;

% Ri_dgi_dt = @(R_i,dg_dt) p * R_i * dR_dx;
% Ri_dgi_dt = @(R_i,dg_dt) (1/R) * dR_dx;

dR_dt_f = @(sum_Ri_dgi_dt) p * sum_Ri_dgi_dt;
dRinv_dt_f = @(R, sum_Ri_dgi_dt) (-p/(R.^2)) * sum_Ri_dgi_dt;

d_dt_Ri_dgi_xd_f = @(R_i, dgi_dt, dgi_dxd) p*R_i*dgi_dt*dgi_dxd;
Ri_d_dt_dgi_xd_f = @(R_i, d_dt_dgi_xd) R_i*d_dt_dgi_xd;

%%% sum_dRi_dxd_p = dR1_dxd_p + dR2_dxd_
%%% sum_d_dt_Ri_dgi_xd = d_dt_R1_dg1_xd + d_dt_R2_dg2_xd
%%% sum_Ri_d_dt_dgi_xd = R1*d_dt_dg1_xd + R2*d_dt_dg2_xd
d_dt_dKS_dxd_f = @(Rinv, dRinv_dt, sum_dRi_dxd_p, sum_d_dt_Ri_dgi_xd, sum_Ri_d_dt_dgi_xd) ...
                    dRinv_dt * sum_dRi_dxd_p + ...
                   Rinv * sum_d_dt_Ri_dgi_xd + ...
                   Rinv * sum_Ri_d_dt_dgi_xd;





%% Building b, symbolic and analytical db_dxd, symbolic and analytical db_dx

% enforce constraints on the input (torques for each joint)
cons_idx = [1];

b = 0;
R = 0;
sum_dRi_dx = 0;
sum_dRi_dxd = 0;
sum_d_dt_Ri_dgi_xd = 0;
sum_Ri_d_dt_dgi_xd = 0;
sum_Ri_dgi_dt = 0;

% u derivatives
du_dxd = [zeros(NB,NB); H_s];
du_dx = jacobian(u_s, x_s).';
dt_du_dxd = [zeros(NB,NB); H_dot];
du_dt = H_dot * xd_s(NB+1:2*NB) + H_s * xdd_s(NB+1:2*NB) + C_dot;

db_dxd_ana = zeros(NB*2, 1);
db_dx_ana = zeros(NB*2, 1);

g_low = @(u, u_min) u - u_min;
g_up = @(u, u_max) u_max - u;

for ii = 1:length(cons_idx)

    %%%%%%%%%%%%%%%%%% d/dx terms %%%%%%%%%%%%%%%%%%
    g_i_low = g_low(u_s(cons_idx(ii)), - umax_s(cons_idx(ii)));
    % g_i_up = g_up(u_s(cons_idx(ii)), umax_s(cons_idx(ii)));

    R = R + R_i(g_i_low);
    % R = R + R_i(g_i_up);
    
    dgi_dx_ana_low = du_dx(:, cons_idx(ii)) * 1;
    dgi_dx_ana_up = du_dx(:, cons_idx(ii)) * -1;

    sum_dRi_dx = sum_dRi_dx + dRi_dx_p(g_i_low, dgi_dx_ana_low);
    % sum_dRi_dx = sum_dRi_dx + dRi_dx_p(g_i_up, dgi_dx_ana_up);


    %%%%%%%%%%%%%%%%%% d/dxd terms %%%%%%%%%%%%%%%%%%
    dgi_dxd_ana_low = du_dxd(:,cons_idx(ii)) * 1;
    dgi_dxd_ana_up = du_dxd(:, cons_idx(ii)) * -1;

    sum_dRi_dxd = sum_dRi_dxd + dRi_dxd_p(g_i_low, dgi_dxd_ana_low);
    % sum_dRi_dxd = sum_dRi_dxd + dRi_dxd_p(g_i_up, dgi_dxd_ana_up);


    dt_dg_dxd_low = (1) * dt_du_dxd(:,cons_idx(ii));
    dg_dxd_low = (1) * du_dxd(:,cons_idx(ii));
    dg_dt_low = (1) * du_dt(cons_idx(ii));
   
    % dt_dg_dxd_up = (-1) * dt_du_dxd(:,cons_idx(ii));
    % dg_dxd_up = (-1) * du_dxd(:,cons_idx(ii));
    % dg_dt_up = (-1) * du_dt(cons_idx(ii));

    sum_d_dt_Ri_dgi_xd = sum_d_dt_Ri_dgi_xd + d_dt_Ri_dgi_xd_f( R_i(g_i_low) , dg_dt_low, dgi_dxd_ana_low);
    % sum_d_dt_Ri_dgi_xd = sum_d_dt_Ri_dgi_xd + d_dt_Ri_dgi_xd_f( R_i(g_i_up) , dg_dt_up, dgi_dxd_ana_up);

    sum_Ri_d_dt_dgi_xd = sum_Ri_d_dt_dgi_xd + Ri_d_dt_dgi_xd_f(R_i(g_i_low), dt_dg_dxd_low);
    % sum_Ri_d_dt_dgi_xd = sum_Ri_d_dt_dgi_xd + Ri_d_dt_dgi_xd_f(R_i(g_i_up), dt_dg_dxd_up);

    sum_Ri_dgi_dt = sum_Ri_dgi_dt + (R_i(g_i_low) * dg_dt_low);
    % sum_Ri_dgi_dt = sum_Ri_dgi_dt + (R_i(g_i_up) * dg_dt_up);


    

end

sum_dRi_dx_sym = jacobian(R,x_s).';
sum_dRi_dxd_sym = jacobian(R,xd_s).';

simplify(sum_dRi_dx_sym/p - sum_dRi_dx)
simplify(sum_dRi_dxd_sym/p - sum_dRi_dxd)

KS = KS_f(R);
dS_dKS = dS_dKS_f(KS);

KS_sym_t = subs(KS, [x_s; xd_s], [X_t; Xd_t]);
dKS_dt_t = diff(KS_sym_t, t);
dKS_dt = subs(dKS_dt_t, diff_vars, new_vars);
dKS_dt_ana = (1/R) * sum_Ri_dgi_dt;

dKS_dx_sym = jacobian(KS,x_s).';
dKS_dxd_sym = jacobian(KS,xd_s).';

dKS_dx = dKS_dx_f(R, sum_dRi_dx);
dKS_dxd = dKS_dxd_f(R, sum_dRi_dxd);

fprintf('Computing KS derivatives')
simplify(dKS_dx_sym - dKS_dx)
simplify(dKS_dxd_sym - dKS_dxd)
simplify(dKS_dt - dKS_dt_ana)

fprintf('Computing S derivatives')
dS_dKS_t = subs(dS_dKS, [x_s; xd_s], [X_t; Xd_t]);
dt_dS_dKS_t = diff(dS_dKS_t, t);
dt_dS_dKS = subs(dt_dS_dKS_t, diff_vars, new_vars);
dt_dS_dKS_ana = (-c) * (sech(c * KS)).^2 * tanh(c * KS) * c * dKS_dt_ana;
simplify(dt_dS_dKS_ana - dt_dS_dKS)

S_KS_sym = S(KS);
S_KS_sym_t = subs(S_KS_sym, [x_s; xd_s], [X_t; Xd_t]);
dS_dt_sym_t = diff(S_KS_sym_t, t);
dS_dt_sym = subs(dS_dt_sym_t, diff_vars, new_vars);
dS_dt_ana = dS_dKS * dKS_dt_ana;

simplify(dS_dt_sym - dS_dt_ana)


fprintf('Computing b derivatives')
b = k_cons * KS.^2 * S(KS);
db_dx_sym = jacobian(b, x_s).';
db_dxd_sym = jacobian(b, xd_s).';

db_dx = k_cons*( 2 * dKS_dx * KS * S(KS) + ...
                dKS_dx * dS_dKS * KS.^2 );

db_dxd = k_cons*( 2 * dKS_dxd * KS * S(KS) + ...
                dKS_dxd * dS_dKS * KS.^2 );

simplify(db_dx_sym - db_dx)
simplify(db_dxd_sym - db_dxd)

fprintf('Computing KS derivatives')

Rinv = 1/R;
dR_dt = dR_dt_f(sum_Ri_dgi_dt);
dRinv_dt = dRinv_dt_f(R, sum_Ri_dgi_dt);

dKS_dxd_sym_t = subs(dKS_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_dKS_dxd_sym_t = diff(dKS_dxd_sym_t, t);
d_dt_dKS_dxd_sym = subs(d_dt_dKS_dxd_sym_t, diff_vars, new_vars);

d_dt_dKS_dxd = d_dt_dKS_dxd_f(Rinv, dRinv_dt, sum_dRi_dxd, sum_d_dt_Ri_dgi_xd, sum_Ri_d_dt_dgi_xd);

simplify(d_dt_dKS_dxd - d_dt_dKS_dxd_sym)
% simplify(db_dxd_sym - db_dxd)

L = (xd_s-Fd).'*G*(xd_s-Fd);
L_cons  = L + b;

%% Building analytical d_dt_db_dxd
fprintf('Computing d_dt_db_dxd')

d_dt_db_dxd_ana = k_cons * ((2 * KS * d_dt_dKS_dxd * S(KS)...
                            + 2 * dKS_dt * dKS_dxd * S(KS)...
                            + 2 * KS * dKS_dxd * dS_dt_sym)...
                            + dS_dKS * d_dt_dKS_dxd * KS.^2 ... 
                            + (dt_dS_dKS * dKS_dxd * KS.^2 ...
                            + dS_dKS * dKS_dxd * 2 * KS * dKS_dt));

%% Build symbolic d_dt_db_dxd

db_dxd_sym_t = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_t, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);

simplify(d_dt_db_dxd_sym - d_dt_db_dxd_ana)


    
    % dt_db_dxd_ana = dt_db_dxd_ana + k_cons * ((2 * dg_dt_low * dg_dxd_low * step_fun(umin_temp, u_temp) + 2 * g_u_low * dt_dg_dxd_low * step_fun(umin_temp, u_temp) + 2 * g_u_low * dg_dxd_low * dS_dt_low) + ...
    %             (dt_dS_dg_low * dg_dxd_low * g_u_low.^2 + subs(dS_dg, SK_s, g_u_low) * dt_dg_dxd_low * g_u_low.^2 + subs(dS_dg, SK_s, g_u_low) * dg_dxd_low * 2 * g_u_low * dg_dt_low));

%% Build symbolic d_dt_db_dxd

db_dxd_sym = jacobian(b, xd_s).';
db_dxd_sym_t = subs(db_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
d_dt_db_dxd_sym_f = diff(db_dxd_sym_t, t);
d_dt_db_dxd_sym = subs(d_dt_db_dxd_sym_f, diff_vars, new_vars);

%% Building symbolic Ginv*d/dt(dL_barr/dxd)
dL_cons_dxd_sym = jacobian(L_cons, xd_s).';
dL_cons_dxd_f_sym = subs(dL_cons_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
dt_dL_cons_dxd_f_sym = diff(dL_cons_dxd_f_sym, t);

dt_dL_cons_dxd_sym = subs(dt_dL_cons_dxd_f_sym, diff_vars, new_vars);
G_inv = inv(G);
p1_v2 = G_inv * dt_dL_cons_dxd_sym;

%% Building analytical Ginv*d/dt(dL_barr/dxd)
dL_dxd_ana = jacobian(L, xd_s).';
dL_dxd_f_ana = subs(dL_dxd_ana, [x_s; xd_s], [X_t; Xd_t]);
dt_dL_dxd_f_ana = diff(dL_dxd_f_ana, t);

dt_dL_dxd_ana = subs(dt_dL_dxd_f_ana, diff_vars, new_vars);
G_inv = inv(G);
p1_ana = G_inv * dt_dL_dxd_ana + G_inv * dt_db_dxd_ana;

%% Building symbolic Ginv*(dL_barr/dx)
dL_cons_dx_sym = jacobian(L_cons, x_s).';
p2_v2 = G_inv * dL_cons_dx_sym;

%% Building analytical Ginv*(dL_barr/dx)
dL_cons_dx_ana = jacobian(L, x_s).' + db_dx_ana;
p2_ana = G_inv * dL_cons_dx_ana;

%% verification
%simplify(db_dx_ana - db_dx_sym, 'Steps', 1) % verify db_dx
%simplify(db_dxd_ana - db_dxd_sym, 'Steps', 1) % verify db_dxd
%simplify(p1_v2 - p1_ana, "Steps", 1) % verify first term of AGHF
%simplify((p2_v2 - p2_ana), 'Steps', 1) % verify second term of AGHF
%simplify(dt_db_dxd_sym - dt_db_dxd_ana, 'Steps', 1)

%% Do final constrained AGHF symbolic
AGHF_RHS = p1_v2 - p2_v2;

%% Store analytical and symbolic db_dxd, Ginv*d/dt(dL_barr/dxd), db_dx
% fp_db_dxd_sym = "sym_generated/get_db_dxd_input_cons_symbolic.m";
% matlabFunction(db_dxd_sym, "File", fp_db_dxd_sym, "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(3), xd_s(4)});
% 
% fp_db_dxd_ana = "sym_generated/get_db_dxd_input_cons_analytical.m";
% matlabFunction(db_dxd_ana, "File", fp_db_dxd_ana, "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(3), xd_s(4)});
% 
% fp_G_inv_d_dt_dL_cons_dxd_sym = "sym_generated/get_G_inv_d_dt_dL_cons_dxd_symbolic.m";
% matlabFunction(p1_v2.', "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
%     xd_s(2), xd_s(3), xd_s(4),...
%     xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_cons_dxd_sym);
%
% fp_G_inv_d_dt_dL_cons_dxd_ana = "sym_generated/get_G_inv_d_dt_dL_cons_dxd_analytical.m";
% matlabFunction(p1_ana.', "Vars", {k_cons,umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
%     xd_s(2), xd_s(3), xd_s(4),...
%     xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_cons_dxd_ana);
%
% fp_db_dx = "sym_generated/get_db_dx_input_cons.m";
% db_dx = jacobian(b, x_s).';
% matlabFunction(db_dx, "File", fp_db_dx, "Vars", {k_cons, umax_s, x_s, xd_s});

%% generate right-hand side AGHF
fp_AGHF_RHS = "sym_generated/get_AGHF_RHS.m";
AGHF_RHS_func = matlabFunction(AGHF_RHS, "Vars", {k, k_cons, x_s, xd_s, xdd_s, umax_s}, "File", fp_AGHF_RHS);

%% generate some unit tests
num_tests = 1000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);
test_Xdd = rand(2*NB, num_tests);
test_Umax = zeros(NB, num_tests);
test_Umax(1,:) = 18;
test_Umax(2,:) = 3.5;
test_k_cons = 50000;
test_k = 50000;
test_U = zeros(NB, num_tests);
AGHF_RHS_res = zeros(2*NB, num_tests);

%% save in file
for ii = 1:num_tests
    test_U(:,ii) = subs(u_s, [x_s; xd_s], [test_X(:,ii); test_Xd(:,ii)]);
end


for ii = 1 : num_tests
    RHS_eval = AGHF_RHS_func(test_k, test_k_cons, test_X(:, ii), test_Xd(:, ii), test_Xdd(:, ii), test_Umax(:, ii));
    AGHF_RHS_res(:, ii) = RHS_eval;
end

fp_data = "../tests/matlab_files/data_aghf_input_constraints_const_k.mat";
save(fp_data, "num_tests", "test_k", "test_k_cons", "test_Umax", "test_X", "test_Xd", "test_Xdd", "test_U", "AGHF_RHS_res");