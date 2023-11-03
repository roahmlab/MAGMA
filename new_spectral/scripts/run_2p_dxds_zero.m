% We solve the double pendulum without state, input or obstacle
% constraints. We enforce dx/ds to be 0 at the borders.

clear all;
clc;
close all;

import aghf.sym_generated.solve_N_jerk_2p;
import utils.extract_joint_from_states;
%%
NB = 2;
x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346 ;   0.7520  ; -3.6478 ;   1.9769];

Q0 = extract_joint_from_states(x0, NB); % each col a joint
Qf = extract_joint_from_states(xf, NB);

qdd_ini = solve_N_jerk_2p(Q0(:, 1), Q0(:, 2));

%%
solve_N_jerk_2p([pi; 0.1], [0; 1e-5])