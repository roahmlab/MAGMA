function [multi_obstacle_barr_func] = generate_multi_obstacle_barr_func(single_obs_barr_func, obs_mat_values, tau)
    % Input:
    % -----
    %   single_obs_barr_func: function : (fk_value, radius) -> barr_value
    %       fk_value: (3, 1)
    %       raidus: (1)

    % Output
    % multi_obstacle_barr_func: function : (x) -> value : maps from state of the system to value of the
    %    multiple obstacle barrier function.

    n_obstacles = size(obs_mat_values, 2);
    function barr_value_total = inner_multi_obstacle_barr_func(fk_value)
        % fk_value: (3, 1) or (2, 1) is the position of the end effector
        barr_value_total = 0;
        for ii = 1 : n_obstacles
            obstacle_position =  obs_mat_values(1 : 3, ii);
            radius = obs_mat_values(4, ii);
            barr_val = single_obs_barr_func(fk_value, radius, tau, obstacle_position);
            barr_value_total = barr_value_total + barr_val;
        end
    end
    multi_obstacle_barr_func = @inner_multi_obstacle_barr_func;

end