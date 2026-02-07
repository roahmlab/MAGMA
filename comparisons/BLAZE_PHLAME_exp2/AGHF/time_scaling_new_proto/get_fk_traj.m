function fk_traj = get_fk_traj(n_times, q_mat, fk_fn)
    % t
    % q_mat: (NB, n_times)
    [~, n_times] = size(q_mat);
    fk_traj = zeros(2, n_times);
    
    for ii = 1 : n_times
        fk_val = fk_fn(q_mat(:, ii));
        fk_traj(:, ii) = fk_val( 1 : 2 );
    end
    
    end