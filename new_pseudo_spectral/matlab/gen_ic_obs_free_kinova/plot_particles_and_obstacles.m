function [] = plot_particles_and_obstacles(fk_sto, obs_mat_values, colors, n_times)
% Helper function to plot particles and obstacles

% Plot particles
for ii = 1:n_times
    x = squeeze(fk_sto(ii, :, 1));
    y = squeeze(fk_sto(ii, :, 2));
    z = squeeze(fk_sto(ii, :, 3));
    plot3(x, y, z, 'MarkerEdgeColor', colors(ii, :), 'MarkerFaceColor', colors(ii, :));
    text(x(end), y(end), z(end), num2str(ii), 'Color', colors(ii, :), 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
end

% Plot obstacles
for ii = 1:size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1:3, ii).', obs_mat_values(4, ii));
end

end