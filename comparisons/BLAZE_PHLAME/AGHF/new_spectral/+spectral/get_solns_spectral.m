function [Q_mat, Qd_mat, Qdd_mat, Qddd_mat, t] = get_solns_spectral(N, NB, dt, x0, xf, dt_cheby_func, sol, ...
    int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_func, ...
    cheby_basis_func, dtt_cheby_func)
    % Inputs:
    % ------
    % N: number of coefficients we are evolving
    % NB : number of bodies
    % dt: float: timestep that defines the points at which we will obtain the solution.
    % x0: (2*NB, 1): [q; qd]  : initial condition
    % xf: (2*NB, 1): [q; qd]  : final condition
    % dt_cheby_func:
    % sol: AGHF ode soln
    %
    % Outputs:
    % -------
    % Q_mat : (numel(t), NB) : each column corresponds to a joint, each row to a discrete time
    % Qd_mat
    % Qdd_mat
    % Qddd_mat

    % Note: this dt might be different from the one used to solve the spectral method.
    % Extracts the spectral solution for specified dt, assumes t_ini=1, t_fin=-1

    t = (-1 : dt : 1).';

    X_0 = utils.extract_joint_from_states(x0, NB); % each column is a joint
    X_f = utils.extract_joint_from_states(xf, NB); % each column is a joint

    dt_cheby_mat = utils.apply_func_to_row_vector(dt_cheby_func, t.');
    opt_coeffs = sol(end, :).';
    % each column corresponds to a joint
    opt_coeffs_mat = spectral.get_opt_coeffs_mat(opt_coeffs, N, NB);
    int_cheby_mat = utils.apply_func_to_row_vector(int_cheby_func, t.');
    cheby_basis_mat = utils.apply_func_to_row_vector(cheby_basis_func, t.');
    dtt_cheby_mat = utils.apply_func_to_row_vector(dtt_cheby_func, t.');

    [Q_mat, Qd_mat, Qdd_mat, Qddd_mat] = spectral.get_joint_derivatives(NB, X_0, X_f, ...    
        opt_coeffs_mat, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
        int_cheby_mat, cheby_basis_mat, t, dt_cheby_mat, dtt_cheby_mat);

end