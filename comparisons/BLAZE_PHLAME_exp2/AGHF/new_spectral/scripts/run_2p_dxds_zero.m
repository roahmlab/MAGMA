% We solve the double pendulum without state, input or obstacle
% constraints. We enforce dx/ds to be 0 at the borders.
% % In this script we compare two ways to obtain qdd, qddd

clear all;
clc;
close all;

import aghf.sym_generated.solve_N_jerk_2p;
import utils.extract_joint_from_states;
import aghf.sym_generated.get_A_jerk_2p;
import aghf.sym_generated.get_f_jerk_2p;
import aghf.sym_generated.N_2p;

% NB = 2;
% q = sym('q', [NB, 1], 'real');
% qd = sym('qd', [NB, 1], 'real');
% qdd = sym('qdd', [NB, 1], 'real');
% qddd = sym('qddd', [NB, 1], 'real');
% N_sym = N_2p(q(1), q(2), qd(1), qd(2), qdd(1), qdd(2), qddd(1), qddd(2));
% N_sym = simplify(N_sym, 'Steps', 100);
% N_sym = N_sym.';
% 
% A_cons = jacobian(N_sym, [qdd; qddd]);
% f_cons = subs(N_sym, [qdd; qddd], zeros(2*NB, 1));
% N_proxy = A_cons * [qdd; qddd] + f_cons;
% simplify(N_proxy - N_sym)
%%
NB = 2;
x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346 ;   0.7520  ; -3.6478 ;   1.9769];

% X0 = extract_joint_from_states(x0, NB); % each col a joint
% Xf = extract_joint_from_states(xf, NB);

% q_0 = X0(:, 1);
% qd_0 = X0(:, 2);
% 
% q_f = Xf(:, 1);
% qd_f = Xf(:, 2);
q_0 = x0(1 : NB);
qd_0 = x0(NB + 1 : 2 * NB);
q_f = xf(1 : NB);
qd_f = xf(NB + 1 : 2 * NB);
%% using the linear sytem
A_jerk_ini = get_A_jerk_2p(q_0, qd_0);
f_jerk_ini = get_f_jerk_2p(q_0, qd_0);
qdd_qddd_ini = A_jerk_ini\ (-f_jerk_ini);

A_jerk_fin = get_A_jerk_2p(q_f, qd_f);
f_jerk_fin = get_f_jerk_2p(q_f, qd_f);
qdd_qddd_fin = A_jerk_fin \ (-f_jerk_fin);

%% using the nonlinear system
jerk_ini = solve_N_jerk_2p(q_0, qd_0); % qdd, qddd
jerk_end = solve_N_jerk_2p(q_f, qd_f); % qdd, qddd

%% Making sure that the solutions actually make N equal to 0
% FOR linear

q1 = q_f(1);
q2 = q_f(2);
qd1 = qd_f(1);
qd2 = qd_f(2);
qdd1 = qdd_qddd_fin(1);
qdd2 = qdd_qddd_fin(2);
qddd1 = qdd_qddd_fin(3);
qddd2 = qdd_qddd_fin(4);
 N_ini_lin = N_2p(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2)


q1 = q_0(1);
q2 = q_0(2);
qd1 = qd_0(1);
qd2 = qd_0(2);
qdd1 = qdd_qddd_ini(1);
qdd2 = qdd_qddd_ini(2);
qddd1 = qdd_qddd_ini(3);
qddd2 = qdd_qddd_ini(4);
 N_ini_lin = N_2p(q1, q2, qd1, qd2, qdd1, qdd2, qddd1, qddd2)

%%
% STILL NOT WORKING FOR THE NONLINEAR SOLVER







