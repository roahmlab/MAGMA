clear all;
clc;
close all;

import dynamics.sym_dynamics.gen_sym_func

fprintf("Running gen_sym_dynamics script \n")
g_v = 9.81;
min_link_no = 1;
max_link_no = 3;
mass_pos = 1.0;

gen_sym_func(g_v, min_link_no, max_link_no, mass_pos)