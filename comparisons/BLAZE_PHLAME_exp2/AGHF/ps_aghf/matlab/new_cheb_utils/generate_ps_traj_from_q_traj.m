function init_Xi = generate_ps_traj_from_q_traj(q_traj, qd_traj, p)
    % generate_ps_traj_from_q_traj Interpolates trajectories at Chebyshev nodes.
    %
    % Given a trajectory between t0=0 and tf=2, this function interpolates to 
    % obtain values at Chebyshev nodes and returns the concatenated states 
    % and their derivatives at those nodes.
    %
    % Args:
    %   q_traj (double matrix): Trajectory matrix of dimensions (n_samples_traj, N).
    %   qd_traj (double matrix): Trajectory derivative matrix of dimensions (n_samples_traj, N).
    %   p (integer): Polynomial degree.
    %
    % Returns:
    %   init_Xi (double matrix): Interpolated state and derivative values at
    %                            Chebyshev nodes, with dimensions 
    %                            ((p+1) x 2N).

    % Number of samples in the input trajectory
    n_samples_traj = size(q_traj, 1);

    % Time vector for the provided trajectory (from 0 to 2)
    t_traj = linspace(0, 2, n_samples_traj);

    % Compute Chebyshev nodes (time values from 1 to -1)
    cheb_t = compute_cheb_t(p);

    % Adjust Chebyshev nodes to query times on the original time scale [0, 2]
    query_times = cheb_t + 1;  % Shifts [1, ... , -1] to [2, ..., 0]

    % Interpolate q_traj and qd_traj at the Chebyshev nodes
    interp_q  = interpolate_matrix(q_traj, t_traj, query_times);
    interp_dq = interpolate_matrix(qd_traj, t_traj, query_times);

    % Concatenate the interpolated positions and derivatives
    init_Xi = [interp_q, interp_dq];
end
