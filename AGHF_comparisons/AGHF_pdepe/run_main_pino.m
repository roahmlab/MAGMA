function [res, t_solve, t_stack] = run_main_pino(k, x0, xf, T, s_max, ...
    t_grids, s_grids, abs_tol, rel_tol, fp_urdf)
% t_grids: int: the number of discretization in time

m = 0; % because of the pde we are solving

t_stack = linspace(0, T, t_grids);
% just for storing
s_stack = [0 logspace(-6, log10(s_max), s_grids-1)];
opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol);% affects ode15s inside pdepe

% assembly functions
lam_pdefun = @(t, s, x, dxds) get_NMT( t, s, x, dxds, fp_urdf, k);
lam_icfun = @(t) base_icfun(t, x0, xf, T);
lam_bcfun = @(tl, xl, tr, xr, s) base_bcfun(tl, xl, tr, xr, s, x0, xf);

tic;
res = pdepe(m, lam_pdefun, lam_icfun, lam_bcfun, t_stack, s_stack, opts_pdepe);
t_solve = toc;

end