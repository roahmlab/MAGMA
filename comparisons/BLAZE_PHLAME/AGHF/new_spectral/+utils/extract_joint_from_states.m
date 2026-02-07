function Q = extract_joint_from_states(x, NB)
    % x = [q; qd], dim(q) = NB
    % Q = [q1;q1d, q2; q2d, ..., q_nb; q_NB_d]    
    Q = zeros(2, NB);
    Q(1, :) = x( 1 : NB );
    Q(2, :) = x( NB + 1 : 2 * NB);

end