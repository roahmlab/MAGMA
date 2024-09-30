function [should_move] = get_should_move_mat(obs_check)
% Gets a matrix that indicates which joints should be moved because they
% are in collision
% should_move : (n_times, NB)

    [n_times, n_obstacles, NB] = size(obs_check);
    should_move = zeros( n_times, NB );
    for ii = 1 : n_obstacles
        curr_mat = squeeze(obs_check(:, ii, :));
        if ii == 1
            should_move = curr_mat;
        else
            should_move = double( (should_move == 1) | (curr_mat == 1));
        end
    end
end