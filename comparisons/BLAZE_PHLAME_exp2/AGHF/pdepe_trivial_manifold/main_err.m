% dx1(t, s) / ds = - s * t, chosen such that we "enforce" the manifold
% dx2(t, s) / ds = -s

clear all;
close all;
clc;


m = 0;
t_ini = 0.0;
T = 1;
% dt = 1e-3;
% ds = 1e-3;
smax = 1;
% t_mesh = 0 : dt : T;
% s_mesh = 0 : ds  : smax;
t_grid = 1e2;
s_grid = 100;
t_mesh = linspace(0, T, t_grid);
s_mesh = linspace(0, smax, s_grid);


h_x1_ini = @(t) t.^2;
h_x2_ini = @(t) t.^3;
% X0 = [h_x1_ini(t_ini); h_x2_ini(t_ini)];
% Xf = [h_x1_ini(T); h_x2_ini(T) ];
X0 = [0; 1];
Xf = [1; 1];


%%
t = 0 : 1e-3 : T;
x1 = X0(1) + ( (Xf(1) - X0(1)) / T ) * t;
x2 = ones(numel(t), 1) * (Xf(1) - X0(1)) / T;
% 
% t0 = T/2;
% k = X0(2) / (t0^2);
% x2 = k .* (t - t0).^2;
% x1 = k .* (t.^3) ./ 3 - k .* t .^2 .* t0 + k .* t0^2 .* t;

figure();
% plot(t, h_x1_ini(t)); hold on;
% plot(t, h_x2_ini(t));
plot(t, x1); hold on;
plot(t, x2);
legend('x1 ini', 'x2 ini')


%%
handle_pdeic = @(t) pde_ic(t, X0, Xf, T);

sol = my_pdepe(m, @simple_pde, handle_pdeic , ...
    @(tL, xL, tR, xR, s) bcfun(tL, xL, tR, xR, s, X0, Xf), ...
    t_mesh, s_mesh);


%%
figure();
plot(t_mesh, sol(end, :, 1)); hold on;
plot(t_mesh, sol(end, :, 2))
legend('x1', 'x2')
%% helper functions
function x_t = pde_ic(t, x0, xf, T)
    x_t(1) = x0(1) + ( (xf(1) - x0(1)) / T ) * t;
    x_t(2) = (xf(1) - x0(1)) / T;
    x_t = x_t.';
end
% function x_t = pde_ic(t, X0, Xf, T)
%     % x1 = X0(1) + ( (Xf(1) - X0(1)) / T ) * t;
%     t0 = T/2;
%     k = X0(2) / (t0^2);
%     x2 = k .* (t - t0).^2;
%     x1 = k .* (t.^3) ./ 3 - k .* t .^2 .* t0 + k .* t0^2 .* t;
%     x_t = [x1; x2];
% end





function [pL, qL, pR, qR] = bcfun(tL, xL, tR, xR, s, X0, Xf)
    qL = [0; 0];
    qR = [0; 0];
    pL = xL - X0;
    pR = xR - Xf;
end

function [c, f, s_o] = simple_pde(t, s, x, dxdt)
    c = [1; 1];
    f = [0; 0];
    s_o = [-s * t; -s];
    % s_o
    % norm(x(2) - dxdt(1))
end
