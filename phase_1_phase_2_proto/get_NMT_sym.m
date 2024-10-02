function [cR, fR, sR] = get_NMT_sym( t, s, x, dxds, dL_dx_func, dL_dxd_func, k, NB, scaling, ...
    obstacles)
    if isempty(obstacles)
        dL_dxd = dL_dxd_func(x, dxds, k, scaling);
        dL_dx = dL_dx_func(x, dxds, k, scaling);
    else
        dL_dxd = dL_dxd_func(x, dxds, k, scaling, obstacles);
        dL_dx = dL_dx_func(x, dxds, k, scaling, obstacles);
    end
    cR = ones(2 * NB, 1);
    fR = dL_dxd;
    sR = -dL_dx;   
end