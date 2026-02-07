clear; clc; close all;
% The idea is to solve the AGHF for a simple problem without using ode15s.

N = 5;
dim = 3;
syms h k 'real';


% t_mesh = sym("t", [1, 2*N - 1], 'real');
t_mesh = 0 : 1 : (2*N-1);
t_mesh = t_mesh * h;
y_mesh = sym("y_", [dim, 2*N - 1], 'real');

% t_real = sym("t_r_", [1, N], 'real');
% t_inte = sym("t_i_", [1, N - 1], 'real');
% 
% y_real = sym("y_r_", [dim, N], 'real');
% y_inte = sym("y_i_", [dim, N - 1], 'real');



% right : ii = 4
ii_right = 4;
[y_right, dydt_right] = pde_interpolate( ...
    t_mesh(ii_right - 1), y_mesh(:, ii_right - 1),...
    t_mesh(ii_right + 1), y_mesh(:, ii_right + 1), ...
    t_mesh(ii_right));

% left: ii = 2
ii_left = 2;
[y_left, dydt_left] = pde_interpolate( ...
    t_mesh(ii_left - 1), y_mesh(:, ii_left - 1),...
    t_mesh(ii_left + 1), y_mesh(:, ii_left + 1), ...
    t_mesh(ii_left));

f_left = get_f_comp(y_left, dydt_left);
f_right = get_f_comp(y_right, dydt_right);

A_left = get_A_comp(y_left, dydt_left, k);
A_right = get_A_comp(y_right, dydt_right, k);

dyds = ( (f_left - f_right) + (A_left + A_right) * (h) ) / (2*h);
dyds = simplify(dyds);
%% helper functions

function f = get_f_comp(y, dydt)
    f = 2 * sym(ones(3, 1));
    f(1) = f(1) * (dydt(1) - y(3));
    f(2) = f(2) * dydt(2);
    f(3) = f(3) * dydt(3);
end

function A = get_A_comp(y, dydt, k)
    A = [
        0;
        0;
        2 * k  * (dydt(1) - y(3))
    ];
end

function [y, dydt] = pde_interpolate(tL, yL, tR, yR, tout)
    % yL, each column is a state vector
    tout = tout(:)';
    nout = length(tout);
    y = yL(:, ones(1, nout));
    dydt = zeros(size(y));
    yRL = yR - yL;

    y = y + yRL * ( (tout - tL) / (tR - tL));
    dydt = yRL * ( ones(1, nout) / (tR - tL));
end