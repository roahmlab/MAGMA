function [res, t_solve, t_stack] = run_main_sym(k, x0, xf, T, s_max, ...
    t_grids, s_grids, abs_tol, rel_tol, NB, scaling)

    % t_grids: int: the number of discretization in time

    m = 0; % because of the pde we are solving

    t_stack = linspace(0, T, t_grids);
    % just for storing
    s_stack = [0 logspace(-6, log10(s_max), s_grids-1)];
    opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol);% affects ode15s inside pdepe

    dL_dx_name = sprintf('dL_dx_%dlink_arm_cm', NB);
    dL_dxd_name = sprintf('dL_dxd_%dlink_arm_cm', NB);

    dL_dx_lam = str2func(string(dL_dx_name));
    dL_dxd_lam = str2func(string(dL_dxd_name));

    lam_pdefun = @(t, s, x, dxds) get_NMT_sym( t, s, x, dxds, dL_dx_lam, dL_dxd_lam, k, NB, ...
        scaling);
    lam_icfun = @(t) base_icfun(t, x0, xf, T);
    lam_bcfun = @(tl, xl, tr, xr, s) base_bcfun(tl, xl, tr, xr, s, x0, xf);

    tic;
    res = pdepe(m, lam_pdefun, lam_icfun, lam_bcfun, t_stack, s_stack, opts_pdepe);
    t_solve = toc;

end