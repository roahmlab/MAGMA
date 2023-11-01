function [x_spe] = get_solns_spectral(dt, x0, xf, dt_cheby_func, NB)
    % Note: this dt might be different from the one used to solve the spectral method.
    % Extracts the spectral solution for specified dt, assumes t_ini=1, t_fin=-1

    t = (-1 : dt : 1).';

    X_0 = utils.extract_joint_from_states(x0, NB); % each column is a joint
    X_f = utils.extract_joint_from_states(xf, NB); % each column is a joint

    dt_cheby_mat = utils.apply_func_to_row_vector(dt_cheby_func, t.');

    % [Q_mat, Qd_mat, Qdd_mat] = get_joint_derivatives(NB, X_0, X_f, ...    
    %     opt_coeffs_mat, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
    %     int_cheby_mat, cheby_basis_mat, t, dt_cheby_mat, dtt_cheby_mat);    

end