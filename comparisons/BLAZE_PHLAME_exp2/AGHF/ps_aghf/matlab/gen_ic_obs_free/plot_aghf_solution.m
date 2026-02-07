function [] = plot_aghf_solution(fk_sto, obs_mat_values)
% Create a visual animation of particles given by fk_sto with static
% sphere obstacles obs_mat_values.
% Input:
% -----
%   fk_sto: (n_times, NB, 3)
%   obs_mat_values: (4, n_obstacles); obs_mat_values(:, ll ) = (x, y, z, R)

[n_times, NB, ~] = size( fk_sto );

figure;
view(3);
axis equal;
hold on;

colors = lines(n_times);

for ii = 1 : n_times
    x = squeeze( fk_sto(ii, :, 1) );
    y = squeeze( fk_sto(ii, :, 2) );
    z = squeeze( fk_sto(ii, :, 3) );
    plot3(x, y, z, 'MarkerEdgeColor', colors(ii, :), 'MarkerFaceColor', colors(ii, :) );
    text(x(end), y(end), z(end), num2str(ii), 'Color', colors(ii, :), 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
end

% Draw obstacles for the first plot
for ii = 1 : size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1 : 3, ii).', obs_mat_values(4, ii));
end


end
