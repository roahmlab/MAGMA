close all; clear; clc;

load('random_config_pendulumns.mat');

save_path = 'blahblah';

for n_links = 2:7
    urdf_filename = ['pen-', num2str(n_links), '.urdf'];
    model = create_model_from_urdf(urdf_filename);

    % initialize the robot here

    for trail_idx = 1:100
        start = startAll(1:n_links, trail_idx);
        goal = goalAll(1:n_links, trail_idx);
        
        tic;

        % run the code here

        runtime = toc;

        % store the states and control inputs
        x = [];
        u = [];

        save(['save_path_n', num2str(n_links), '_trail', num2str(trail_idx), '.mat'], 'start', 'goal', 'x', 'u', 'runtime');
    end
end