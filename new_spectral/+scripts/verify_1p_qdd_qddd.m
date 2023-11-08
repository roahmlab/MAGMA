clear all;
clc;
close all;

NB = 1;

x0 = [pi; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346 ;   -3.6478 ];

% x0 = rand(2, 1);
% xf = rand(2, 1);

q0 = x0(1);
qd_0 = x0(2);
qf = xf(1);
qd_f = xf(2);
% qd_f = 5 ;

A_ini = aghf.sym_generated.get_A_cons_1p(q0, qd_0);
f_ini = aghf.sym_generated.get_f_cons_1p(q0, qd_0);


A_fin = aghf.sym_generated.get_A_cons_1p(qf, qd_f);
f_fin = aghf.sym_generated.get_f_cons_1p(qf, qd_f);

%%
qdd_qddd_ini = A_ini \ (- f_ini);
qdd_qddd_fin = A_fin \ (- f_fin);
%%

qdd_ini = qdd_qddd_ini(1);
qddd_ini = qdd_qddd_ini(2);

qdd_fin = qdd_qddd_fin(1);
qddd_fin = qdd_qddd_fin(2);

% q1,qd1,qdd1,qddd1,u_max1,x_max1,x_max2
u_max = 10;
x_max_1 = 10;
x_max_2 = 10;

% aghf.sym_generated.N_state_cons_1p(q0, qd_0, qdd_ini, qddd_ini, ...
%     u_max, x_max_1, x_max_2);

aghf.sym_generated.N_state_cons_1p(qf, qd_f, qdd_fin, qddd_fin, ...
    u_max, x_max_1, x_max_2)