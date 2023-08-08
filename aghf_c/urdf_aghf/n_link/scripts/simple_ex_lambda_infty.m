% The idea is to explore how \lambda -> \infty affects the solver for a simple example.
close all; clc; clear all;


m = 0;
T = 1;
N = 200;
Ns = 200;
smax = 100;
tstack = linspace(0, T, N);
s_mesh = [0 logspace(-4, log10(smax), Ns-1)];
Y0 = [0; 0; 0];
Yf = [1; 0; 0];
opts_pde = odeset('AbsTol', 1e-4);
lamb_get_bc = @(tl, xl, tr, xr, s) get_bc(tl, xl, tr, xr, s, Y0, Yf);
% sol = my_pdepe(m, get_pde, get_ic, lamb_get_bc, t, s_mesh, options);
tic;
sol = my_pdepe(m, ...
    @(t, s, y, DyDt) get_pde_v2(t, s, y, DyDt), ...
    @(t) get_ic(t, Y0, Yf, T),...
    @(tl, xl, tr, xr, s) get_bc(tl, xl, tr, xr, s, Y0, Yf), ...
    tstack,...
    s_mesh,...
    opts_pde);
end_time = toc;
figure(1);
% plot(sol(end, :, 1)); hold on; 
% plot(sol(end, :, 2)); hold on; 
plot(sol(end, :, 1));
% legend('x1', 'x2', 'u');
fprintf("Elapsed time %f \n", end_time);

%% now forward simulated with the controls
u_sol = sol(end, :, 3);
% tstack, the tspan
x0 = Y0(1);

[t_sim, x_sim] = ode45( ...
    @(t, y) get_interp_control(tstack, u_sol, t), ...
    tstack, x0);

%%
figure(1)
plot(tstack, sol(end, :, 1)); hold on;
plot(tstack, x_sim);
title("x1 pde solution");
legend("pdepe solution", "pdepe forward simulated");
title("PDEPE SOLUTION: state x1, T = 1s, k=1000");
ylabel('state x1');


%% helper functions

function u = get_interp_control(t_all, u_all, t)
    u = interp1(t_all, u_all, t);
end

function [c, f, a] = get_pde_v2(t, s, y, DyDt)
    % hard coded
    k = 1000;
    y_1 = y(1);
    y_2 = y(2);
    y_3 = y(3);
    yd_1 = DyDt(1);
    yd_2 = DyDt(2);
    yd_3 = DyDt(3);
    
    c = [1; 1; 1];
    f = 2 * [yd_1 - y_3; yd_2; yd_3];
    a = [0; 0; 2 * k * (yd_1 - y_3)];
    % a = [0; 0; sign(yd_1 - y_3)*10];

    % fprintf("time: %f a value: %f\n", t, f(2));

end

function [c, f, a] = get_pde(t, s, y, DyDt)
    % hard coded
    k = 100;
    y_1 = y(1);
    y_2 = y(2);
    y_3 = y(3);
    yd_1 = DyDt(1);
    yd_2 = DyDt(2);
    yd_3 = DyDt(3);
    
    c = [k; k; 1];
    f = 2 * [k * (yd_1 - y_3); k * yd_2; yd_3];
    a = [0; 0; 2 * k * (yd_1 - y_3)];
end

function yt_0 = get_ic(t, Y0, Yf, T)
    yt_0 = Y0 + t * ( Yf - Y0 ) / T;
    yt_0(2) = Y0(2) + sin(pi * (t/T)); 
    % what happens if you start with
    % an unfeasible trajectory?
    yt_0(3) = Y0(3) + sin(pi * (t/T));
end

function [pl, ql, pr, qr] = get_bc(tl, xl, tr, xr, s, Y0, Yf)
    % hard coded for this example
    pl = xl - Y0;
    ql = zeros(3, 1);
    
    pr = xr - Yf;
    qr = zeros(3, 1);
end