%% Main file to run all GPOPS no obstacle comparisons for both the double pendulum and kinova

addpath(genpath(pwd));


N = 10; %number of runs

for i = 1:N
    run("pendulum_swing_up/Pinnochio_dynamics/n_link_swingup_pino_GPOPS_main.m")
end


for i = 1:N
    run("kinova_no_obs/kinova_no_obs_GPOPS_main.m")
end