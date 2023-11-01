function [d_opt_coeff_ds] = compute_derivative_opt_coeff(n_value, N, NB, t, w_cheby)
    % Computes dc / ds of the coefficients we are optimizing
    % This uses gauss-chebyshev quadrature

    d_opt_coeff_ds = zeros(NB*N, 1);
    N_qd = N + 3;
    % each row corresponds to a coeff
    cheby_opt_mat = ( cos( acos(t) * [3:N_qd-1] ) ).';

    for ii = 1 : NB
        d_opt_coeff_ds( (ii-1)*N + 1 : ii * N ) = ...
            (cheby_opt_mat * n_value(:, ii)) .* w_cheby;
        % (2 / pi) * (cheby_opt_mat * n_value(:, ii)) .* w_cheby;
    end   

end