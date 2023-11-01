function [coeffs_mat] = get_coeffs_from_sol(ode_sol, x0, xf, t, int_opt_coeffs_func, poly_opt_func, ...
    Int_bccoeffs, x_bccoeffs, int_cheby_func, N, NB)
    % Input:
    % -----
    % x0: (2*NB, 1) : initial conditions, x0 = [q_0; qd_0]
    % xf: (2*NB, 1) : final   conditions, x0 = [qf_0; qfd_0]
    % % Ouptut:
    % ------
    % coeffs_mat: all the coefficients, not just the ones we are optimizing over
    %   each column corresponds to a joint.

    X_0 = utils.extract_joint_from_states(x0, NB); % each column is a joint
    X_f = utils.extract_joint_from_states(xf, NB); % each column is a joint

    coeffs_mat = zeros((N+4), NB); % each column corresponds to a joint
    opt_coeffs = ode_sol(end, :).';
    opt_coeffs_mat = spectral.get_opt_coeffs_mat(opt_coeffs, N, NB); % each column corresponds to a joint

    for ii = 1 : NB
        opt_coeffs = opt_coeffs_mat(:, ii);
        x0 = X_0(:, ii);
        xf = X_f(:, ii);
        coeffs_mat(:, ii) = spectral.chebcoeffint(opt_coeffs, x0, xf, t, int_opt_coeffs_func, ...
            poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_func);
    end
        
end