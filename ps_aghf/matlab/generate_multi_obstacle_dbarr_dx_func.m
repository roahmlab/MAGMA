% Note: the way this is constructed I am calling single_obs_barr_func twice
%   once in inner_multi_obstacle_dbarr_dx_func and again in inner_multi_obstacle_barr_func
function [multi_obstacle_dbarr_dx_func] = generate_multi_obstacle_dbarr_dx_func(single_dbarr_dx_func, obs_mat_values, tau, NB)
    n_obstacles = size(obs_mat_values, 2);

    function dbarr_dx_total = inner_multi_obstacle_dbarr_dx_func(fk_value, dFK_dx)
        dbarr_dx_total = zeros(2*NB, 1);
        for ii = 1 : n_obstacles
            obstacle_position =  obs_mat_values(1 : 3, ii);
            radius = obs_mat_values(4, ii);
            barr_val = single_obs_barr_func(fk_value, radius, tau, obstacle_position);
            dbarr_x = single_dbarr_dx_func(obstacle_position, dFK_dx, tau, fk_value, NB, barr_val);
            dbarr_dx_total = dbarr_dx_total + dbarr_x;
        end
    end
    multi_obstacle_dbarr_dx_func = @inner_multi_obstacle_dbarr_dx_func;
end