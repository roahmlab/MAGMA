clear; clc; close all;

fp_pend = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pend.urdf';
fp_kinova = '/home/awdw/geo_roahm/DRD/urdf/kinova.urdf';

% create the Matlab model in Roy Featherstone format
model_dpend = create_model_from_urdf(fp_pend);
model_kinova = create_model_from_urdf(fp_kinova);

n_tries = 1000;
[mean_dpend, var_dpend]= time_diff(model_dpend, n_tries);
[mean_kinova, var_kinova]= time_diff(model_kinova, n_tries);
mean_dpend
% var_dpend
mean_kinova
% var_kinova
%%
function [mean_time, var_time] = time_diff(model, n_tries)
    elapsed_vec = zeros(n_tries, 1);
    n = model.NB;
    for ii = 1 : n_tries
        q = rand(n, 1);
        qd = rand(n, 1);
        tic;
        [M, C, a, b] = differentiate_FDcrb(model, q, qd);
        elapsed = toc;
        elapsed_vec(ii, 1) = elapsed;
    end
    mean_time = mean(elapsed_vec);
    var_time = var(elapsed_vec);
end

