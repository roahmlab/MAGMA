% The goal of this script is that the N generated with the refactored code
% yields the same result as the old N that was generated with a messy 
% code.
clear all;
clc;
close all;

import aghf.sym_generated.N_2p_control_state_cons

n_samples = 10;
q1 = rand(n_samples, 1);
q2 = rand(n_samples, 1);
qd1 = rand(n_samples, 1);
qd2 = rand(n_samples, 1);
qdd1 = rand(n_samples, 1);
qdd2 = rand(n_samples, 1);
qddd1 = rand(n_samples, 1);
qddd2 = rand(n_samples, 1);
u_max1 = 100;
u_max2 = 100;
x_max1 = 100;
x_max2 = 100;
x_max3 = 100;
x_max4 = 100;

new_N = N_2p_control_state_cons(q1,q2,qd1,qd2,qdd1,qdd2, ...
    qddd1,qddd2,u_max1,u_max2,x_max1,x_max2,x_max3,x_max4);

old_N = N_w_control_state_2p(q1,q2,qd1,qd2,qdd1,qdd2, ...
    qddd1,qddd2,u_max1,u_max2,x_max1,x_max2,x_max3,x_max4);

norm(new_N - old_N)