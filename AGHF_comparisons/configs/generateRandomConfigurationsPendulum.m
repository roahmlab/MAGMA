% Generate random configurations for pendulums

clear; clc;

number_of_instances = 100;
max_NB = 7;

% from -pi to pi
startAll = 2 * pi * rand(max_NB, number_of_instances) - pi;
goalAll = 2 * pi * rand(max_NB, number_of_instances) - pi;

save('random_config_pendulumns.mat', 'startAll', 'goalAll');