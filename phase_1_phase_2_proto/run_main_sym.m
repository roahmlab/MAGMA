function [res, t_solve, t_stack] = run_main_sym(k, x0, xf, T, s_max, ...
    t_grids, s_grids, abs_tol, rel_tol, NB, scaling, dL_dx_name,...
    dL_dxd_name, obstacles, lam_icfun, k_cons, L_prime_name, use_out_fcn)

    % t_grids: int: the number of discretization in time

    m = 0; % because of the pde we are solving

    t_stack = linspace(0, T, t_grids);
    % just for storing
    s_stack = [0 logspace(-6, log10(s_max), s_grids-1)];



    % dL_dx_name = sprintf('dL_dx_%dlink_arm_cm', NB);
    % dL_dxd_name = sprintf('dL_dxd_%dlink_arm_cm', NB);

    dL_dx_lam = str2func(string(dL_dx_name));
    dL_dxd_lam = str2func(string(dL_dxd_name));
    L_prime_lam = str2func(string(L_prime_name));

    % affects ode15s inside pdepe
    if use_out_fcn
        out_lam = @(t, y, flag) output_func(t, y, flag, k, scaling, ...
            k_cons, obstacles, L_prime_lam, NB, t_grids);
        
        opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol, ...
            'OutputFcn', out_lam);
    else
        opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol);
    end

    lam_pdefun = @(t, s, x, dxds) get_NMT_sym( t, s, x, dxds, ...
        dL_dx_lam, dL_dxd_lam, k, NB, ...
        scaling, obstacles, k_cons);

    % lam_icfun = @(t) base_icfun(t, x0, xf, T);
    lam_bcfun = @(tl, xl, tr, xr, s) base_bcfun(tl, xl, tr, xr, s, x0, xf);

    % Add event that computes the action functional
    % and maybe also dx/ds

    tic;
    res = my_pdepe(m, lam_pdefun, lam_icfun, lam_bcfun, t_stack, ...
        s_stack, opts_pdepe);
    t_solve = toc;

end

function status =  output_func(t, y, flag, k, scaling, k_cons, ...
    obstacle_matrix, L_prime_lam, NB, n_times)
    if isempty(flag)
        Xi = reshape(y, [ 2 * NB, n_times ] );
        a = 1;
    end

    status = 0;
end