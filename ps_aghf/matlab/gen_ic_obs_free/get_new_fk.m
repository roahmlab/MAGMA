function [new_pos_fk, obs_diff, obs_dist, obs_check] = get_new_fk(obs_mat_values, pos_fk_sto, scaling)
% Given the obstacles generates an FK that is not in collision.
% Output:
% -----
% obs_dist: (n_times, n_obstacles, n_joints)
%   obs_check(3, 1, 4): is the L2 distance between the center of the obstacle 1 and the FK of the joint 1 at time time 3
% obs_check: (n_times, n_obstacles, n_joints) : similar but 1 corresponds
% to collision and 0 to no collision.
% obs_offset: (n_times, n_joints, 3)

if nargin < 3
    scaling = 1.1;
end

[n_times, NB, ~] = size(pos_fk_sto);
[~, n_obstacles] = size(obs_mat_values);

obs_diff = zeros(n_times, n_obstacles, NB, 3);
obs_dist = zeros( n_times, n_obstacles, NB );
obs_check = zeros( n_times, n_obstacles, NB );
new_pos_fk = zeros(n_times, NB, 3);

% this could be vectorized
for ii = 1 : n_times
    new_fk = squeeze( pos_fk_sto(ii, :, : ) );
    for jj = 1 : n_obstacles
        obs_center = obs_mat_values(1 : 3, jj).';
        obs_radius = obs_mat_values( 4, jj ).';
        [new_fk, old_diff, old_dist, old_check] = get_new_fk_single(obs_center, obs_radius, new_fk, scaling);

        obs_diff(ii, jj, :, :) = old_diff;
        obs_dist(ii, jj, :) = old_dist;
        obs_check(ii, jj, :) = old_check;
    end
    new_pos_fk(ii, :, :) = new_fk;
end

end