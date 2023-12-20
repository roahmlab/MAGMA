close all; clear; clc;

urdf_filename = 'kinova.urdf';

% make sure this is global path
urdf_filename = which(urdf_filename);

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
model = rmfield(model, "transmissionInertia");

% finite difference step size
step_size = 1e-6;

%% FDab
testFunctionHandle = @(z)testFunction_FDab(urdf_filename, model.NB, z);
max_differences = gradient_checker(testFunctionHandle, [], model.NB, -ones(3*model.NB,1), ones(3*model.NB,1), 100, step_size);

disp(max_differences);

%% rnea
testFunctionHandle = @(z)testFunction_rnea(urdf_filename, model.NB, z);
max_differences = gradient_checker(testFunctionHandle, [], model.NB, -ones(3*model.NB,1), ones(3*model.NB,1), 100, step_size);

disp(max_differences);

%% centroidal
testFunctionHandle = @(z)testFunction_centroidal(urdf_filename, model.NB, z);
max_differences = gradient_checker(testFunctionHandle, [], 6 * 2, -ones(3*model.NB,1), ones(3*model.NB,1), 100, step_size);

disp(max_differences);

%% helper functions
function [c, gc] = testFunction_FDab(urdf_filename, NB, z)
    q = z(1:NB);
    qd = z(NB+1:2*NB);
    tau = z(2*NB+1:3*NB);

    [c, p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau] = differentiate_FDab_mex(urdf_filename, q, qd, tau);

    gc = [p_qdd_p_q, p_qdd_p_qd, p_qdd_p_tau];
end

function [c, gc] = testFunction_rnea(urdf_filename, NB, z)
    q = z(1:NB);
    qd = z(NB+1:2*NB);
    qdd = z(2*NB+1:3*NB);

    [c, p_tau_p_q, p_tau_p_qd, p_tau_p_qdd] = differentiate_rnea_mex(urdf_filename, q, qd, qdd);

    % This is just inertia matrix
    % pinocchio only fills in the upper triangle part!
    p_tau_p_qdd = p_tau_p_qdd + p_tau_p_qdd';
    for i = 1:NB
        p_tau_p_qdd(i,i) = 0.5 * p_tau_p_qdd(i,i);
    end

    gc = [p_tau_p_q, p_tau_p_qd, p_tau_p_qdd];
end

function [c, gc] = testFunction_centroidal(urdf_filename, NB, z)
    q = z(1:NB);
    qd = z(NB+1:2*NB);
    qdd = z(2*NB+1:3*NB);

    [hg, dhg, dh_dq, dh_dv, dhdot_dq, dhdot_dv, dhdot_da] = differentiate_centroidal_mex(urdf_filename, q, qd, qdd);

    c = [hg; dhg];

    gc = [dh_dq,    dh_dv,    zeros(6, NB);
          dhdot_dq, dhdot_dv, dhdot_da];
end