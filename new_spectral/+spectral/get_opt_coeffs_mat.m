function coeff_mat = get_opt_coeffs_mat(opt_coeffs, N, NB)
    coeff_mat = zeros(N, NB); % each column corresponds to a joint
    for ii = 1 : NB
        coeff_mat(:, ii) = opt_coeffs( (ii-1)*N + 1 : ii * N);
    end
end