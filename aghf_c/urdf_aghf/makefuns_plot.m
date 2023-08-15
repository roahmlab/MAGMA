function funs = makefuns_plot
    funs.get_result_Y=@get_result_Y;
    funs.get_fwd_dyn=@get_fwd_dyn;
    funs.plot_ini_end_curve=@plot_ini_end_curve;
    funs.plot_trajectory=@plot_trajectory;
end

function [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = get_result_Y(res)
    % Extracting out inputs and forward simulating dynamics
    n = res.n;
    N = res.N;
    m_dim = res.m_dim;
    m = res.m;
    sol = res.sol;
    tstack = res.tstack;

    Y_sol = zeros(2*n + m_dim, N);
    Yd_sol = zeros(2*n + m_dim, N);

    for ii = 1 : (2*n + m_dim)
        [qi, dqi] = pdeval(m, tstack, sol(end, :, ii), tstack);
        Y_sol(ii, :) = qi;
        Yd_sol(ii, :) = dqi;
    end

    X_sol = Y_sol(1 : 2*n, :);
    Xd_sol = Yd_sol(1 : 2*n, :);
    U_sol = Y_sol(2*n+1 : end, :);
    Ud_sol = Yd_sol(2*n+1 : end, :);    
    
end

function [t, X_ode] = get_fwd_dyn(ode_func_h, res, Y_sol, Yd_sol)
    n = res.n;
    model = res.model;  
    B = res.B;

    tstack = res.tstack;
    x0 = res.Y0(1 : 2 * n);
    U_sol = Y_sol(2*n+1 : end, :);

    [t, X_ode] = ode15s(@(t, x) ode_func_h(t, x, U_sol, tstack, n, model, B), tstack, x0);
end

function plot_ini_end_curve(res_1, res_2, idx_1, idx_2, fig_num)
    figure(fig_num);

    X_ini = res_1.sol(1, :, idx_1);
    Y_ini = res_1.sol(1, :, idx_2);
    plot(X_ini, Y_ini, 'k', 'Linewidth' , 2); hold on;

    X_1 = res_1.sol(end, :, idx_1);
    Y_1 = res_1.sol(end, :, idx_2);
    plot(X_1, Y_1, 'b', 'Linewidth' , 2); hold on;

    if ~ isempty(res_2)
        X_2 = res_2.sol(end, :, idx_1);
        Y_2 = res_2.sol(end, :, idx_2);
        plot(X_2, Y_2, 'r', 'Linewidth' , 2); hold on;

        legend("initial curve", strcat("lambda=", string(res_1.lambda)), ...
            strcat("lambda=", string(res_2.lambda)));
    else
        legend("initial curve", strcat("lambda=", string(res_1.lambda)) );
    end

    title('Curve of state: ' + string(idx_1) + "-" + string(idx_2))


end

function plot_trajectory(Y_sol_1, X_ode_1, Y_sol_2, X_ode_2, idx_state, fig_num, res_1, res_2)
    figure(fig_num);

    plot(res_1.tstack, Y_sol_1(idx_state, :), 'Linewidth' , 2); 
    hold on;
    plot(res_1.tstack, X_ode_1(:, idx_state), 'Linewidth' , 2);
    hold on;

    if ~ isempty(Y_sol_2)
        plot(Y_sol_2(idx_state, :), 'Linewidth' , 2);
        hold on;
    end

    if ~ isempty(X_ode_2)
        plot(X_ode_2(:, idx_state), 'Linewidth' , 2);
        legend("pde 1", "fwd 1, k="+string(res_1.lambda), "pde 2", ...
            "fwd 2, k=" + string(res_2.lambda) );
    else
        legend("pde 1", "fwd 1, k=" + string(res_1.lambda) + "smax=" + string(res_1.smax) + "time=" + string(res_1.elapsed_time) );
    end


    title("Trajectories of state " + string(idx_state));

end