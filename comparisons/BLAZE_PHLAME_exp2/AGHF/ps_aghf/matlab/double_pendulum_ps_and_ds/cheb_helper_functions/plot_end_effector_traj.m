function plot_end_effector_traj(x, q_mat, obs_mat_values, label_str)

q1 = q_mat * chebinterp(x(:,1));
q2 = q_mat * chebinterp(x(:,2));

% figure; 
plot( cos(q1) + cos(q1+q2), sin(q1) + sin(q1+q2), 'DisplayName', label_str);

% title(title_str)

hold on;

for i = 1:size(obs_mat_values, 2)
    xc = obs_mat_values(1, i) - obs_mat_values(4, i);
    % yc = obs_mat_values(2, i) - obs_mat_values(4, i);
    yc = obs_mat_values(3, i) - obs_mat_values(4, i); % because our FK are for the XZ plane
    width = 2 * obs_mat_values(4, i);
    height = 2 * obs_mat_values(4, i);
    rectangle('Position', [xc, yc, width, height], 'Curvature', [1, 1], 'EdgeColor', 'b', 'LineWidth', 2);
    hold on;
end

hold on;
plot( cos(x(:,1)) + cos(x(:,1)+x(:,2)), sin(x(:,1)) + sin(x(:,1)+x(:,2)), 'r*')
axis([-0.5 2.5 -2 2])
legend;
end