function [] = plot_two_configs(fk_ini, fk_end, obs_mat_values)

% Plot two FK configurations with sphere obstacles represented by
% `obs_mat_values`

NB = size(fk_ini, 1);

figure;

% Create the first subplot for the first 3D plot (first row)
subplot(2, 1, 1);
view(3);
axis equal;
hold on;
grid on;

% Draw obstacles for the first plot
for ii = 1 : size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1 : 3, ii).', obs_mat_values(4, ii));
end

% Plot joint paths for the first plot
colors = lines(NB); % Generates NB distinguishable colors
for ii = 1 : NB
    x = fk_ini(ii, 1);
    y = fk_ini(ii, 2);
    z = fk_ini(ii, 3);
    plot3(x, y, z, 'o', 'MarkerEdgeColor', colors(ii, :), 'MarkerFaceColor', colors(ii, :)); % Filled circular marker
    text(x, y, z, num2str(ii), 'Color', colors(ii, :), 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
end

% Create the second subplot for the second 3D plot (second row)
subplot(2, 1, 2); % 2 rows, 1 column, 2nd plot
view(3);
axis equal;
hold on;
grid on;

% Draw obstacles for the second plot
for ii = 1 : size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1 : 3, ii).', obs_mat_values(4, ii));
end

% Plot joint paths for the second plot
for ii = 1 : NB
    x = fk_end(ii, 1);
    y = fk_end(ii, 2);
    z = fk_end(ii, 3);   
    plot3(x, y, z, 'o', 'MarkerEdgeColor', colors(ii, :), 'MarkerFaceColor', colors(ii, :)); % Filled circular marker
    text(x, y, z, num2str(ii), 'Color', colors(ii, :), 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
end

end