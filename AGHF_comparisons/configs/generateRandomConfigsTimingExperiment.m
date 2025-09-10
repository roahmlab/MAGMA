% Generate random configurations for to use to evaluate timings

clear; clc;

number_of_instances = 1000;
max_NB = 44;

% from -5 to 5
xs = -5 + 10 * rand(number_of_instances, max_NB);
xds = -5 + 10 * rand(number_of_instances, max_NB);
xdds = -5 + 10 * rand(number_of_instances, max_NB);

save('x_xd_xdd_RHS_benchmark_experiment.mat', 'xs', 'xds', 'xdds');