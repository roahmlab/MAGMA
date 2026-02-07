function [q, qd, qdd, qddd] = get_single_joint_derivatives(opt_coeffs, ...
    x0, xf, t, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, ...
    x_bccoeffs, int_cheby_mat, cheby_basis_mat, dt_cheby_mat, dtt_cheby_mat)

    [coeffs_q, q] = spectral.chebcoeffint_faster(opt_coeffs, x0, xf, t, ...
        int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_mat);
    coeffs_qd = coeffs_q(2 : end);
    qd = cheby_basis_mat * coeffs_qd;
    qdd = dt_cheby_mat * coeffs_qd;

    if nargout > 3
        qddd = dtt_cheby_mat * coeffs_qd;
    end
end