% N_2p
% fn_jerk_A = "get_A_jerk_2p.m";
% fn_jerk_f = "get_f_jerk_2p.m";

% N_2p_control_state_cons

clear all;
close all;
clc;

NB = 2;
% x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [    5.2346 ;   0.7520  ; -3.6478 ;   1.9769];
x0 = rand(4, 1);
xf = rand(4, 1);


q_0 = x0(1 : NB);
qd_0 = x0(NB + 1 : 2 * NB);
q_f = xf(1 : NB);
qd_f = xf(NB + 1 : 2 * NB);

A_jerk_ini = aghf.sym_generated.get_A_jerk_2p(q_0, qd_0);
f_jerk_ini = aghf.sym_generated.get_f_jerk_2p(q_0, qd_0);
qdd_qddd_ini = A_jerk_ini\ (-f_jerk_ini);
qdd_ini_cons = qdd_qddd_ini(1 : NB);
qddd_ini_cons = qdd_qddd_ini(NB + 1 : 2 * NB);


A_jerk_fin = aghf.sym_generated.get_A_jerk_2p(q_f, qd_f);
f_jerk_fin = aghf.sym_generated.get_f_jerk_2p(q_f, qd_f);
qdd_qddd_fin = A_jerk_fin \ (-f_jerk_fin);
qdd_fin_cons = qdd_qddd_fin(1 : NB);
qddd_fin_cons = qdd_qddd_fin(NB + 1 : 2 * NB);

%% N without any constraints

aghf.sym_generated.N_2p(q_0(1), q_0(2), qd_0(1), qd_0(2), qdd_ini_cons(1),...
    qdd_ini_cons(2), qddd_ini_cons(1), qddd_ini_cons(2))

aghf.sym_generated.N_2p(q_f(1), q_f(2), qd_f(1), qd_f(2), qdd_fin_cons(1),...
    qdd_fin_cons(2), qddd_fin_cons(1), qddd_fin_cons(2))

%% N with constraints
u_max = inf * ones(NB, 1);
x_max = inf * ones(2*NB, 1);
qdd_ini_cons = rand(2, 1);

a1 = aghf.sym_generated.N_2p_control_state_cons(q_0(1), q_0(2), qd_0(1), ...
    qd_0(2), qdd_ini_cons(1), qdd_ini_cons(2), qddd_ini_cons(1), ...
    qddd_ini_cons(2), u_max(1), u_max(2), x_max(1), x_max(2), ...
    x_max(3), x_max(4));

a2 = 2*aghf.sym_generated.N_2p(q_0(1), q_0(2), qd_0(1), ...
    qd_0(2), qdd_ini_cons(1), qdd_ini_cons(2), qddd_ini_cons(1), ...
    qddd_ini_cons(2));

norm(a1-a2)

%%
% q1 = [ -1.5707963267949
%      -9.92063202420734e-13
%      -4.92267600536722e-08
%       -0.00162854166248272];
% q2 = [0
%      -3.87797433054615e-13
%       -1.9249022667478e-08
%      -0.000636809566939817];
% 
% aghf.sym_generated.N_2p_control_state_cons(q1(1), q2(1), q1(2), ...
%     q2(2), q1(3), q2(3), q1(4), ...
%     q2(4), u_max(1), u_max(2), x_max(1), x_max(2), ...
%     x_max(3), x_max(4))
% 
% aghf.sym_generated.N_2p(q1(1), q2(1), q1(2), ...
%     q2(2), q1(3), q2(3), q1(4), ...
%     q2(4), u_max(1), u_max(2), x_max(1), x_max(2), ...
%     x_max(3), x_max(4))














