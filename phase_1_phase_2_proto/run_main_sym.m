function [res, t_solve, t_stack] = run_main_sym(k, x0, xf, T, s_max, ...
    t_grids, s_grids, abs_tol, rel_tol, NB, scaling, dL_dx_name,...
    dL_dxd_name, obstacles, lam_icfun, k_cons, L_prime_name, use_out_fcn, ...
    barr_name, c_cons, g_max_name, act_fn_ph1, g_ph1, barr_fn_ph1, fk_fn, ...
    db_dx_fn)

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
    barr_lam = str2func(string(barr_name));
    g_max_lam = str2func(string(g_max_name));
    db_dx_lam = str2func(string(db_dx_fn));


    lam_pdefun = @(t, s, x, dxds) get_NMT_sym( t, s, x, dxds, ...
        dL_dx_lam, dL_dxd_lam, k, NB, ...
        scaling, obstacles, k_cons, c_cons);

    % affects ode15s inside pdepe
    if use_out_fcn
        dt = T / ( t_grids - 1);
        out_lam = @(t, y, flag) output_func(t, y, flag, k, scaling, ...
            k_cons, obstacles, L_prime_lam, NB, t_grids, dt, ...
            barr_lam, g_max_lam, c_cons, act_fn_ph1, g_ph1, barr_fn_ph1, ...
            fk_fn, lam_pdefun, db_dx_lam);
        
        opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol, ...
            'OutputFcn', out_lam);
    else
        opts_pdepe = odeset('RelTol', rel_tol, 'AbsTol', abs_tol);
    end
    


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
    obstacle_matrix, L_prime_lam, NB, n_times, dt, barr_val_lam, ...
    g_max_lam, c_cons, act_fn_ph1, g_ph1, barr_fn_ph1, fk_fn, ...
    lam_pdefun, db_dx_lam)
    if isempty(flag)
        Xi = reshape(y(:, 1), [ 2 * NB, n_times ] );
        dt_Xi = zeros( size( Xi ) );
        dt_Xi(:, 1 : end - 1) = ...
            ( Xi(:, 2 : end) - Xi(:, 1 : end - 1) ) ./ dt;
        dt_Xi( :, end ) = ...
            ( Xi(:, end) - Xi(:, end - 1) ) ./ dt;

        % Riemmanian sum to compute action functional
        actional = sum( L_prime_lam( Xi, dt_Xi, k, scaling, k_cons, ...
            obstacle_matrix, c_cons) .* dt );

        % compute max g value
        g_max_vec = zeros(n_times, 1);
        for ii = 1 : n_times
            g_max_vec(ii) = g_max_lam(Xi(:, ii), dt_Xi(:, ii), k, scaling, ...
                k_cons, obstacle_matrix, c_cons);

        end

        %%% DEBUGGING LOOP
        % fk_fn = @(x) [-(cos(x(1, :)) + cos(x(1, :) + x(2, :)));
        %                 sin(x(1, :)) + sin(x(1, :) + x(2, :)); 
        %                 0 * x(1, :)];
        % fk_matrix = fk_fn( Xi( 1 : 2, : ) );

        % for 
        % fk_fn = @(x) [-(cos(x(1, :)) + cos(x(1, :) + x(2, :)));
        %                 sin(x(1, :)) + sin(x(1, :) + x(2, :)); 
        %                 0 * x(1, :)];
        % for ii = 1 : size( obstacle_matrix, 1)
        %     obs_center = obstacle_matrix(ii, 1 : 3).';
        %     obs_radius = obstacle_matrix(ii, 4);
        % 
        %     fk_matrix = fk_fn( Xi( 1 : 2, : ) );
        % 
        % 
        %     % for jj = 1 : size(Xi, 2)
        %     %     fk_val = fk_fn(Xi())
        %     % end
        % 
        % 
        % end

        %%%

        % g_max_vec = g_max_lam(Xi, dt_Xi, k, scaling, k_cons, ...
        %     obstacle_matrix, c_cons);
        idx = 61; % 61 is the stucked time step
        barr_val = sum( barr_val_lam( Xi, dt_Xi, k, scaling, k_cons, ...
            obstacle_matrix, c_cons) .* dt );

        % x_s, xd_s, k, scaling, k_cons, obstacle_matrix, c_cons

        fprintf("s: %f, actional: %f, max(g): %f, barr_val: %f \n", ...
            t(1), actional, max(g_max_vec), barr_val);

        % fk_val = fk_fn([Xi(1, idx); Xi(2, idx)]);

        % fprintf("idx=60: q1: %f, q2: %f, fk_val1: %f, fk_val2: %f \n", ...
        %     Xi(1, idx), Xi(2, idx),fk_val(1), fk_val(2) );

        % if t(1) >= 0.000076
        % [c1, f1, r1] = lam_pdefun(1, 1, Xi(:, idx), dt_Xi(:, idx));
        % 
        % fprintf("s: %f, actional: %f, max(g): %f, barr_val: %f, rhs(1): %f, rhs(2): %f, rhs(3): %f, rhs(4): %f \n", ...
        %     t(1), actional, max(g_max_vec), barr_val, ...
        %     r1(1), r1(2), r1(3), r1(4));
        % 
        % if t(1) >= 0.1
        %     a = 1;
        % end

        end

    status = 0;
end