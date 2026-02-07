function [new_fk_mat, curr_diff, curr_dist, curr_check] = get_new_fk_single(obs_center, obs_radius, curr_fk, scaling)
% Given an obstacle (obs_center, obs_radius) and curr_fk, computes
% `new_fk_mat` such that the position of all joints are outside all of the
% obstacles.
% `curr_check` is computed for `curr_fk`, that is why in other scripts we
% call this function to check for a collision using curr_fk.

if nargin < 4
    scaling = 1.1;
end

% computes for a specific configuration(fixed time) and a single obstacle
% try
curr_diff = curr_fk - obs_center;
% catch
%     a = 1;
% end

curr_dist = vecnorm(curr_diff, 2, 2); % l2 norm
curr_check = double(squeeze(curr_dist < obs_radius) );
curr_direction = curr_diff ./ repmat(curr_dist, 1, 3); % remove repmat and vectorize
push_dist = obs_radius - curr_dist;
offset_obs = curr_direction .* push_dist .* curr_check .* scaling;
new_fk_mat = curr_fk + offset_obs;

end