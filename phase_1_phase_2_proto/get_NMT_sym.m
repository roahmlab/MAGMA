function [cR, fR, sR] = get_NMT_sym( t, s, x, dxds, dL_dx_func, ...
    dL_dxd_func, k, NB, scaling, ...
    obstacles, k_cons, c_cons)
    % if isempty(obstacles)
    %     dL_dxd = dL_dxd_func(x, dxds, k, scaling);
    %     dL_dx = dL_dx_func(x, dxds, k, scaling);
    % else
    %     dL_dxd = dL_dxd_func(x, dxds, k, scaling, obstacles);
    %     dL_dx = dL_dx_func(x, dxds, k, scaling, obstacles);
    % end
    

    dL_dxd = dL_dxd_func(x, dxds, k, scaling, k_cons, obstacles, c_cons);
    dL_dx = dL_dx_func(x, dxds, k, scaling, k_cons, obstacles, c_cons);

    cR = ones(2 * NB, 1);
    fR = dL_dxd;
    sR = -dL_dx;

    fprintf("t: %f, s: %f, norm(rhs) %f x1: %f, x2: %f \n", t, s, norm(sR), x(1), x(2));

    if norm(sR) > 0
        a = 1;
    end
    % 
    % if isnan(norm(sR))
    %     a = 1;
    % end

    % if s >= 0.000053
    %     sR = sR .* 0;
    % end

end