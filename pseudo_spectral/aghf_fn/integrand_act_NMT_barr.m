function act = integrand_act_NMT_barr( t, qfunc, x, dx, K, urdf_fn, barr_func, FK_info )
    NB = size(x, 2) / 2;
    X_mat = zeros(2*NB, numel(t));
    Dx_mat = zeros(2*NB, numel(t));
    for ii = 1 : 2 * NB
        X_mat(ii, :) = apply_func_to_vector(qfunc,t) * chebinterp(x(:, ii));
        Dx_mat(ii, :) = apply_func_to_vector(qfunc,t) * chebinterp(dx(:, ii));
    end

    % maybe the x will need a transpose
    if ~isempty(FK_info)
        FK_n = FK_info.FK(X_mat(1:NB));
    else
        fprintf("FK info empty!\n");
    end
    % the following line might fail or might require an apply_func_to_vector
    barr_value = barr_func(FK_n);

    L_vec = get_L_mex(urdf_fn, X_mat(1:NB, :), X_mat(NB+1 : 2*NB, :), Dx_mat(1:NB, :), Dx_mat(NB+1 : 2*NB, :), K);
    act = barr_value * L_vec;
end