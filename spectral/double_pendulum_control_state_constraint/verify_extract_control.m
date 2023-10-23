clear; close all; clc;
NB = 2;
x = rand(2*NB, 1);
xd = zeros(2*NB, 1); 
xd(1 : NB) = x (NB + 1 : 2*NB);
xd(NB + 1 : 2 * NB) = rand(NB, 1);
[u_all, u_real] = extract_point_control(x, xd, NB, @mass_func, @cor_func,...
    @gravity_func, 1, 1);