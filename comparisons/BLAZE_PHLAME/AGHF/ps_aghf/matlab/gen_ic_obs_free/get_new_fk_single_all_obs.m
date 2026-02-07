function [obs_free_fk, before_diff, before_dist, before_check] = get_new_fk_single_all_obs(obs_mat_values, curr_fk)

% Given the current forward kinematics of all joints for a specific time
% and the sphere obstacles represented by `obs_mat_values` computes a
% collision free FK `obs_free_fk`.
% NB : number of bodies
% Inputs:
% --------
%       obs_mat_values: (4, n_obstacles)
%       curr_fk: (NB, 3)
% Output:
% ---------
%       obs_free_fk: (NB, 3)
%       before_diff: (n_obstacles, NB, 3)
%       before_dist: (n_obstacles, NB)
%       before_check: (n_obstacles, NB)


[~, n_obstacles] = size(obs_mat_values);
[NB, ~] = size(curr_fk);

% compute the difference to the center of all the obstacles
diff_obstacles = zeros(n_obstacles, NB, 3);
for ii = 1 : n_obstacles
    diff_obstacles(ii, :, :) = curr_fk - obs_mat_values(1:3, ii);
end



end
