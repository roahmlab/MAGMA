% dx1(t, s) / ds = - s * t, chosen such that we "enforce" the manifold
% dx2(t, s) / ds = -s

% clear all;
close all;
clc;

global M_manifold

X0 = [0; 1];
Xf = [1; 1];
m = 0;
T = 1;
% dt = 1e-3;
% ds = 1e-3;
smax = 10;
% t_mesh = 0 : dt : T;
% s_mesh = 0 : ds  : smax;
t_grid = 1e2;
s_grid = 1e2;
t_mesh = linspace(0, T, t_grid);
s_mesh = linspace(0, smax, s_grid);

handle_pdeic = @(t) pde_ic(t, X0, Xf, T);


%%
t = 0 : 1e-3 : T;
x1 = X0(1) + ( (Xf(1) - X0(1)) / T ) * t;
x2 = ones(numel(t), 1) .* (Xf(1) - X0(1)) / T;
figure();
% plot(t, x1); hold on;
plot(t, x2);
legend('x1 ini', 'x2 ini')


%%
sol = my_pdepe(m, @simple_pde, handle_pdeic , ...
    @(tL, xL, tR, xR, s) bcfun(tL, xL, tR, xR, s, X0, Xf), ...
    t_mesh, s_mesh);


%%
figure();
plot(t_mesh, sol(end, :, 1));
figure; plot(t_mesh, sol(end, :, 2),'r')
% legend('x1', 'x2')
%% helper functions
function x_t = pde_ic(t, x0, xf, T)
    x_t(1) = x0(1) + ( (xf(1) - x0(1)) / T ) * t;
    x_t(2) = (xf(1) - x0(1)) / T;
    x_t = x_t.';
end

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
    % s_o
    % norm(x(2) - dxdt(1))
end