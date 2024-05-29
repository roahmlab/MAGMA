% A script to generate and verify the jacobian of NMT with the barrier

clear;
close all;
clc;

addpath('sym_generated/');
addpath('../../pseudo_spectral/NMT_double_pendulum_pino');
%% IMPORTANT PLEASE READ
%This flag will switch from using the end effector FK to the elbow FK just
%to generate test data to verify things for double pendulum urdf with fixed
%end effector joint

use_elbow_FK = 1;


%% Initialize variables
NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;
n_obstacles = 1;
% syms m_v 'real'
% syms l_v 'real'

q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');
obs_mat_s = sym('obs_mat_s', [4, n_obstacles], 'real');

xmax_s = sym('x_max', [2*NB, 1], 'real');
u_s = sym('u', [NB, 1], 'real');
ud_s = sym('u_d', [NB, 1], 'real');
udd_s = sym('u_dd', [NB, 1], 'real');

% now we want to compute d/dt of pL_pxd
% for that we will create symbols that are functions of time
syms t 'real';
X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));
% Make the symbols functions of time
for ii = 1 : 2 * NB
    % Commented a different way to the the same thing
    % eval("syms " + "x" + num2str(ii) + "(t)");
    % eval("syms " + "xd" + num2str(ii) + "(t)");
    % eval("syms " + "xdd" + num2str(ii) + "(t)");
    % X_t(ii) = eval("x" + num2str(ii) + "(t)");
    % Xd_t(ii) = eval("xd" + num2str(ii) + "(t)");
    % Xdd_t(ii) = eval("xdd" + num2str(ii) + "(t)");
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

%% Define numerical values for evaluation
Nt = 1;
idx = 1;

x = [0.678735154857774;0.757740130578333;0.743132468124916;0.392227019534168];
xd = [0.655477890177557;0.171186687811562;0.706046088019609;0.031832846377421];
xdd = [0.276922984960890;0.046171390631154;0.097131781235848;0.823457828327293];

if use_elbow_FK
    %Elbow in collision
    obs_mat = [-0.76; 0; 0.620; 0.1];
else
    %EE in collision
    obs_mat = [-0.85; 0; 1.60; 0.1];
end


%not in collision
% obs_mat = [0.0; 0; 1.60; 0.1];

% x = rand(2*NB, Nt);
% xd = rand(2*NB, Nt);
% xdd = rand(2*NB, Nt);

k_num = 1e4;
k_cons_num = k_num;

%% Generate symbolic componenets of the AGHF equation ( G, Lagrangian, etc )

syms k real
G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));
% G = diag([k k 1 1])


D_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

D_s = D_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); D_s\(-C_s)]);

F_bar_inv = blkdiag(eye(NB), D_s);
G = F_bar_inv' * G_diag * F_bar_inv;


%% Build constraint penalty function
syms k_cons

k_step = 50; % called c in my math notes
%scaling c that shows how closely to the unit step function the function should act k_step
% step_fun = @(tt,tt1) 0.5 + 0.5*tanh(k_step*(tt-tt1));
step_fun = @(y) 0.5 + 0.5*tanh(k_step*y);

% Functions for the end effector
FK_func = @(x) [-(cos(x(1,:)) + cos(x(1,:)+x(2,:)));
                0 * x(1,:);
                sin(x(1,:)) + sin(x(1,:)+x(2,:))
                ];

dFK_dx_func = @(x) [ sin(x(2,:) + x(1,:)) + sin(x(1,:)), sin(x(2,:) + x(1,:));
                     0, 0;
                    cos(x(2,:) + x(1,:)) + cos(x(1,:)),  cos(x(2,:) + x(1,:))];

% Make anonymous function for End effector FK 2nd Derivative
d2FK_dx2_func = @(x) cat(3,...
                        [ cos(x(2,:) + x(1,:)) + cos(x(1,:)), cos(x(2,:) + x(1,:));
                        0, 0;
                        -sin(x(2,:) + x(1,:)) - sin(x(1,:)),  -sin(x(2,:) + x(1,:))],...
                        [ cos(x(2,:) + x(1,:)), cos(x(2,:) + x(1,:));
                        0, 0;
                        -sin(x(2,:) + x(1,:)),  -sin(x(2,:) + x(1,:))] );
                        


% functions for the first joint(the base that is static)
FK_base_func = @(x) [ 0 * x(1,:);  0 * x(1,:);  0 * x(1,:)];
dFK_dx_base = @(x) [0* x(1,:), 0 * x(1,:), 0;
                    0*x(1,:), 0 * x(1,:), 0];

% functions for the second joint(connecting first and second link)
FK_second_func = @(x) [-cos(x(1,:)) ;
                        0 * x(1,:);
                        sin(x(1,:))
                        ];
dFK_dx_second = @(x) [
    sin(x(1, :)), 0, cos(x(1, :));
    0, 0, 0
    ];

% inequality constraint for obstacles
ineq_func = @(fk_val, c, R) R^2 - norm(fk_val - c)^2;

if use_elbow_FK
    FK_func = FK_second_func;
end

b = 0;

for ii = 1 : n_obstacles
    curr_c = obs_mat_s(1 : 3, ii);
    curr_R = obs_mat_s(4, ii);

    % end barrier 
    ineq_val = ineq_func(FK_func(x_s), curr_c, curr_R);
    b_3rd_sym = k_cons * (ineq_val^2) * step_fun(ineq_val);
    b = b + b_3rd_sym;
end

%% Now we compute NMT
L = (xd_s-Fd).'*G*(xd_s-Fd);
L_cons  = L + b;

g_cell = cell(n_obstacles,1);
dg_dx_cell = cell(n_obstacles,1);
ddg_ddx_cell = cell(n_obstacles,1);

%get necessary constraint function derivatives
for i = 1:length(n_obstacles)
    curr_c = obs_mat_s(1 : 3, ii);
    curr_R = obs_mat_s(4, ii);
    g_cell{i,1} = ineq_func(FK_func(x_s), curr_c, curr_R);
    dg_dx_cell{i,1} = jacobian(g_cell{i,1},x_s).';
    ddg_ddx_cell{i,1} = jacobian(dg_dx_cell{i,1},x_s);
end


db_i = @(g,dg_dx) 0.5*k_cons*g*dg_dx*( 2 + 2*tanh(k_step*g) + k_step*g*(sech(k_step*g))^2);

%breaking up constraint into S and dS_dx
S_i = @(g) 0.5*(1 + tanh(k_step * g));
dS_i_dx = @(g,dg_dx) 0.5*k_step*dg_dx*(sech(k_step*g))^2;
dS_i_dg = @(g) 0.5*k_step*(sech(k_step*g))^2;

d__dS_i_dg__dx = @(g,dg_dx) -k_step^2 * (sech(k_step*g))^2 * tanh(k_step * g) * dg_dx;
% ddS_i_ddx =  0.5*k_step^2*


%testing chain rule
% syms x1 gfun(x1)
% dS_i_dg(gfun)
% diff(ans,x1)

db_dx_sym = jacobian(b,x_s).';
db_dx_ana = 0;
for i = 1:n_obstacles
    db_dx_ana = db_dx_ana + db_i(g_cell{i,1},dg_dx_cell{i,1});
end

db_dx_ana
ddb_i_p1 = @(g,dg_dx) g*(2 * dg_dx * S_i(g) + g * dS_i_dg(g) * dg_dx);


ddb_i_p1_sym = ddb_i_p1(g_cell{i,1},dg_dx_cell{i,1})

%verify that analytical expression matches symbolic one
db_dx_err = simplify(db_dx_sym - db_dx_ana)

ddb_i_p1_eval = double(subs(ddb_i_p1_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
db_dx_sym_eval = double(subs(db_dx_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
db_dx_ana_eval = double(subs(db_dx_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));

g_eval = double(subs(g_cell{1,1},[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
dg_dx_eval = double(subs(dg_dx_cell{1,1},[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
dS_i_dg_eval = dS_i_dg(g_eval);

%% Building symbolic Ginv*d/dt(dL_barr/dxd)
pL_cons_pxd = jacobian(L_cons,xd_s).';
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_cons_pxd_f = subs(pL_cons_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_cons_pxd_f = simplify(diff(pL_cons_pxd_f,t)); % derivative with respect to time


% replace back with the symbols that corresponds to the diff(.)
dt_pL_cons_pxd = subs(dt_pL_cons_pxd_f, diff_vars, new_vars );
G_inv = inv(G);
% p1 = simplify(G_inv*dt_pL_barr_pxd,'Steps',100)
p1_v2 = (G_inv*dt_pL_cons_pxd);


%% Building analytic Ginv*d/dt(dL_barr/dxd)
pL_pxd = jacobian(L,xd_s).';

Ginv_pL_pxd = G_inv * pL_pxd;
% replace the vars with in pL_pxd since we will be taking a d/dt of it
pL_pxd_f = subs(pL_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pL_pxd_f = simplify(diff(pL_pxd_f,t)); % derivative with respect to time
% replace back with the symbols that corresponds to the diff(.)
dt_pL_pxd = subs(dt_pL_pxd_f, diff_vars, new_vars );

Ginv_dt_pL_pxd = G_inv*dt_pL_pxd;

p1_ana = Ginv_dt_pL_pxd;

p1_ana_eval = double(subs(p1_ana,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));
p1_sym_eval = double(subs(p1_v2,[x_s; xd_s; xdd_s],[x(:,idx); xd(:,idx); xdd(:,idx)]));

p1_err = p1_ana_eval - p1_sym_eval

% p1_err = simplify((p1_v2-p1_ana),'Steps',1)



%% Building symbolic Ginv*(dL_barr/dx)
pL_cons_px = jacobian(L_cons,x_s).';

% p2 = simplify(G_inv*pL_barr_px,'Steps',100)
p2_v2 = (G_inv*pL_cons_px);

%% Building analytic Ginv*(dL_barr/dx)
pL_px = jacobian(L,x_s).';

pL_cons_px_ana = pL_px + db_dx_ana;

p2_ana = G_inv * pL_cons_px_ana;

p2_ana_eval = double(subs(p2_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
p2_sym_eval = double(subs(p2_v2,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));

p2_err = p2_ana_eval - p2_sym_eval

% simplify((p2_v2-p2_ana),'Steps',1)


%% Do final constrained AGHF analytical vs symbolic
NMT_sym = p1_v2 - p2_v2;
NMT_ana = p1_ana - p2_ana;

NMT_no_barr = p1_v2 - G_inv*pL_px;

NMT_ana_eval = double(subs(NMT_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
NMT_sym_eval = double(subs(NMT_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));

NMT_err = NMT_ana_eval - NMT_sym_eval
% simplify((NMT_sym-NMT_ana),'Steps',1)




%% START SECOND DERIVATIVES
d2b_dx2_sym = jacobian(db_dx_sym,x_s);

ddb_i_p1 = @(g,dg_dx) (2 * dg_dx * S_i(g) + g * dS_i_dg(g) * dg_dx) * dg_dx.';
ddb_i_p2 = @(g,dg_dx,ddg_ddx) g * 2 * (ddg_ddx * S_i(g) + dg_dx * (dS_i_dg(g) * dg_dx).' );
ddb_i_p3 = @(g,dg_dx) g * dS_i_dx(g, dg_dx) * dg_dx.';
ddb_i_p4 = @(g,dg_dx,ddg_ddx) g * g * (dg_dx * (d__dS_i_dg__dx(g,dg_dx)).' + dS_i_dg(g)*ddg_ddx);



ddb_i = @(g,dg_dx,ddg_ddx) k_cons * (ddb_i_p1(g,dg_dx) + ddb_i_p2(g,dg_dx,ddg_ddx) + ...
                                     ddb_i_p3(g,dg_dx) + ddb_i_p4(g,dg_dx,ddg_ddx) );


% %% Verify the 2nd derivs P1
% %verify dS_i_dx
% S_i_sym = S_i(g_cell{1,1});
% dS_i_dx_sym = jacobian(S_i_sym,x_s).';
% dS_i_dx_ana = dS_i_dx(g_cell{1,1},dg_dx_cell{1,1});
% dS_i_dx_ana2 = dS_i_dg(g_cell{1,1}) * dg_dx_cell{1,1};
% 
% dS_i_dx_sym_eval = double(subs(dS_i_dx_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))
% dS_i_dx_ana_eval = double(subs(dS_i_dx_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))
% dS_i_dx_ana2_eval = double(subs(dS_i_dx_ana2,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))
% 
% 
% d2b_dx2_ana_1_func = @(g,dg_dx) (2 * dg_dx * S_i(g) + g * dS_i_dg(g) * dg_dx) * dg_dx.';
% d2b_dx2_ana_2_func = @(g,dg_dx) (2 * dg_dx * S_i(g) + g * dS_i_dg(g) * dg_dx);
% 
% 
% d2b_dx2_ana_1 = d2b_dx2_ana_1_func(g_cell{1,1},dg_dx_cell{1,1});
% d2b_dx2_ana_2 = d2b_dx2_ana_2_func(g_cell{1,1},dg_dx_cell{1,1});
% 
% d__d2b_dx2_ana_2__dx = jacobian(d2b_dx2_ana_2,x_s);
% 
% d2b_dx2_ana2 = k_cons * ( d2b_dx2_ana_1 + g_cell{1,1} * d__d2b_dx2_ana_2__dx );
% 
% d2b_dx2_sym_eval = double(subs(d2b_dx2_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))
% d2b_dx2_ana2_eval = double(subs(d2b_dx2_ana2,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))
% 
% 
% %% Verify the 2nd derivs P2
% db_dx_p1_func = @(g,dg_dx) 2 * g * dg_dx * S_i(g);
% db_dx_p1 = db_dx_p1_func(g_cell{1,1},dg_dx_cell{1,1});
% 
% ddb_ddx_p2_ana_func = @(g,dg_dx,ddg_ddx) (2 * dg_dx * S_i(g) + g * dS_i_dg(g) * dg_dx) * dg_dx.';
% ddb_ddx_p2_ana = ddb_ddx_p2_ana_func(g_cell{1,1},dg_dx_cell{1,1},ddg_ddx_cell{1,1});
% 
% ddb_ddx_p2_sym = jacobian(db_dx_p1,x_s);
% 
% ddb_ddx_p2_ana_eval = double(subs(ddb_ddx_p2_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
% ddb_ddx_p2_sym_eval = double(subs(ddb_ddx_p2_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
% 
% ddb_ddx_p2_ana_eval - ddb_ddx_p2_sym_eval

%% Verify analytical 2nd derivative of barrier
d2b_dx2_ana = 0;
for i = 1:length(n_obstacles)
    d2b_dx2_ana = d2b_dx2_ana + ddb_i(g_cell{i,1},dg_dx_cell{i,1},ddg_ddx_cell{i,1});
end
% d2b_dx2_ana = ddb_i(g1,dg1_dx,ddg1_ddx) + ddb_i(g2,dg2_dx,ddg2_ddx);

% Evaluate them numerically
d2b_dx2_ana_eval = double(subs(d2b_dx2_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));
d2b_dx2_sym_eval = double(subs(d2b_dx2_sym,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]));

d2b_dx2_ana_eval - d2b_dx2_sym_eval

% simplify(d2b_dx2_sym-d2b_dx2_ana)

%% Verify FK double derivative with barrier
FK = FK_func(x);
dFK_dx = dFK_dx_func(x);
d2FK_dx2 = d2FK_dx2_func(x);

d2FK_dx2_perm = permute(d2FK_dx2,[3,1,2]);

for i = 1:NB
    d2FK_dx2_m_FK_m_c(:,i) = d2FK_dx2_perm(:,:,i) * (FK -  obs_mat(1:3));
end

ddg_ddx_ana_eval = - 2 * (d2FK_dx2_m_FK_m_c + dFK_dx.' * dFK_dx)
ddg_ddx_sym_eval = double(subs(ddg_ddx_cell{1, 1},[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))

ddg_ddx_ana_eval - ddg_ddx_sym_eval(1:NB, 1:NB)

%% Verify NMT jacobian with barrier
NMT_jac_x = jacobian(NMT_sym,x_s);
dG_inv_dxp1 = sym(zeros([2*NB,2*NB,2*NB]));
dG_inv_dxp1_m_db_dx = sym(zeros([2*NB,2*NB]));

for i = 1:2*NB
    dG_inv_dxp1(:,:,i) = diff(G_inv,x_s(i));
    dG_inv_dxp1_m_db_dx(:,i) = dG_inv_dxp1(:,:,i) * db_dx_ana;
end

%first make sure NMT_nobarr is correct
NMT_no_barr_sym_eval = double_pend_NMT(k_num, x(:,idx), xd(:,idx), xdd(:,idx));
NMT_no_barr_ana_eval = double(subs(NMT_no_barr,[k; x_s; xd_s; xdd_s],[k_num; x(:,idx); xd(:,idx); xdd(:,idx)]));

NMT_no_barr_sym_eval - NMT_no_barr_ana_eval

NMT_no_barr_jac = jacobian(NMT_no_barr,x_s);

NMT_jac_x_ana = NMT_no_barr_jac - G_inv*d2b_dx2_ana - dG_inv_dxp1_m_db_dx;

NMT_jac_x_sym_eval = double(subs(NMT_jac_x,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))
NMT_jac_x_ana_eval = double(subs(NMT_jac_x_ana,[k; k_cons; obs_mat_s; x_s; xd_s; xdd_s],[k_num; k_cons_num; obs_mat; x(:,idx); xd(:,idx); xdd(:,idx)]))

NMT_jac_x_sym_eval - NMT_jac_x_ana_eval

%% Save things to mat file for unit testing
test_X = x';
test_Xd = xd';
test_Xdd = xdd';
test_k = k_num;
jac_res = NMT_jac_x_ana_eval;
c_cons = k_step;
k_cons = k_cons_num;
cd('../psaghf/tests/matlab_files')
save('data_aghf_activated_obs_constraint_jacobian', ...
    "test_X", "test_Xd", "test_Xdd", "test_k", "jac_res", ...
    "k_cons","c_cons", "obs_mat")