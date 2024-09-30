function [] = plot_scenario_and_obstacles(fk_sto, obs_mat_values, image_title, save_image)
% Create a visual animation of particles given by fk_sto with static
% sphere obstacles obs_mat_values.
% Input:
% -----
%   fk_sto: (n_times, NB, 3)
%   obs_mat_values: (4, n_obstacles); obs_mat_values(:, ll ) = (x, y, z, R)

[n_times, ~, ~] = size(fk_sto);

% Create a new figure
fig = figure;

% Define colors for each time step
colors = lines(n_times);

% Views for the subplots
views = {
    [3], 'Isometric View';
    [2], 'Top View';
    [-1 0 0], 'Side View 1';
    [0 -1 0], 'Side View 2';
};

% Plot in each subplot
for k = 1:4
    subplot(2, 2, k); % Position k in the 2x2 grid
    hold on;
    axis equal;
    view(views{k, 1});
    title(views{k, 2});
    plot_particles_and_obstacles(fk_sto, obs_mat_values, colors, n_times);
end

sgtitle(image_title);

% Save or display the figure
if save_image
    % Set the figure size to 500x500 pixels
    set(fig, 'Position', [100, 100, 500, 500]);
    % Save the figure
    saveas(fig, [image_title + '.png']);
    close(fig);
else
    % Display the figure
    set(fig, 'Position', [100, 100, 500, 500]);
end

end
