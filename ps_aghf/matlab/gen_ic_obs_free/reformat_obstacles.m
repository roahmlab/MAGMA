function [obs_mat_values] = reformat_obstacles(obstacles_array)
% reformats the obstacles from the ARMOUR format to the aghf format: each
% column represents an obstacle. The first 3 values are the position of the
% center of the sphere and the last value is the radius of the sphere.

obs_mat_values = zeros(length(obstacles_array), 4);
for i = 1:length(obstacles_array)
    obs_mat_values(i, 1:3) = obstacles_array{i}(:,1);
    obs_mat_values(i, 4) = min(diag(obstacles_array{i}(:,2:4))); % choose the smallest generator as the radius
end
obs_mat_values = obs_mat_values.';

end