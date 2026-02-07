function [Q_mat, Qd_mat, Qdd_mat, Qddd_mat] = get_joint_derivatives(NB, X_0, X_f, ...
    opt_coeffs_mat, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
    int_cheby_mat, cheby_basis_mat, t, dt_cheby_mat, dtt_cheby_mat)
    % X_0, X_f, opt_coeffs_mat: EACH COLUMN corresponds to a joint

    n_t = numel(t);
    Q_mat = zeros(n_t, NB); % each column corresponds to a joint q1 to q_NB
    Qd_mat = zeros(n_t, NB);
    Qdd_mat = zeros(n_t, NB);
    Qddd_mat = zeros(n_t, NB);

    for ii = 1 : NB
        opt_coeffs = opt_coeffs_mat(:, ii);
        x0 = X_0(:, ii);
        xf = X_f(:, ii);
        [q, qd, qdd, qddd] = spectral.get_single_joint_derivatives(opt_coeffs, x0, xf, t, ...
            int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
            int_cheby_mat, cheby_basis_mat, dt_cheby_mat, dtt_cheby_mat);
        Q_mat(:, ii) = q;
        Qd_mat(:, ii) = qd;
        Qdd_mat(:, ii) = qdd;
        Qddd_mat(:, ii) = qddd;
    end
end