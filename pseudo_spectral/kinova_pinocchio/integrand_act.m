function act = integrand_act( t, qfunc, x, dx, K, urdf_fn )
    NB = size(x, 2) / 2;
    X_mat = zeros(2*NB, numel(t));
    Dx_mat = zeros(2*NB, numel(t));
    for ii = 1 : 2 * NB
        X_mat(ii, :) = apply_func_to_vector(qfunc,t) * chebinterp(x(:, ii));
        Dx_mat(ii, :) = apply_func_to_vector(qfunc,t) * chebinterp(dx(:, ii));
    end
    act = get_L_mex(urdf_fn, X_mat(1:NB, :), X_mat(NB+1 : 2*NB, :), Dx_mat(1:NB, :), Dx_mat(NB+1 : 2*NB, :), K);
end