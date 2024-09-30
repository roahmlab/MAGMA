
function [n_collisions] = get_n_collisions(obs_mat_values, curr_fk, radius_offset)
% obs_mat_values: (4, n_obstacles)

[~, n_obstacles] = size(obs_mat_values);
n_collisions = 0;

for ii = 1 : n_obstacles
    obs_center = obs_mat_values(1:3, ii).';
    obs_center = reshape(obs_center, 1, 1, 3);
    obs_radius = obs_mat_values(4, ii);
    curr_diff = curr_fk - obs_center;
    curr_dist = vecnorm(curr_diff, 2, 3); % l2 norm
    curr_check = double(squeeze(curr_dist < obs_radius + radius_offset) );
    n_collisions = n_collisions + sum(curr_check, "all");
end

end

