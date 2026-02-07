close all; clear; clc;

urdf_filename = 'iiwa14.urdf';

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

% finite difference step size
step_size = 1e-7;

%% FDab
testFunctionHandle = @(z)testFunction_FDcrb(model, model.NB, z);
max_differences = gradient_checker(testFunctionHandle, [], model.NB, -ones(2*model.NB,1), ones(2*model.NB,1), 100, step_size);

disp(max_differences);

%% centroidal
testFunctionHandle = @(z)testFunction_centroidal(model, model.NB, z);
max_differences = gradient_checker(testFunctionHandle, [], 6 + 3, -ones(2*model.NB,1), ones(2*model.NB,1), 100, step_size);

disp(max_differences);

%% helper functions
function [c, gc] = testFunction_FDcrb(model, NB, z)
    q = z(1:NB);
    qd = z(NB+1:2*NB);

    [H, C, dHdq, dCdx] = differentiate_FDcrb(model, q, qd);

    c = H * ones(NB,1) + C;

    dcdq = einsum(dHdq, ones(NB,1), 'ijk,jl->ikl') + dCdx(:,1:NB);
    dcdq_d = dCdx(:,NB+1:2*NB);
        
    gc = [dcdq, dcdq_d];
end

function [c, gc] = testFunction_centroidal(model, NB, z)
    q = z(1:NB);
    qd = z(NB+1:2*NB);

    [hg, com, dhgdx, dcomdq] = differentiate_CMM(model, q, qd);

    c = [hg; com];

    gc = [dhgdx; dcomdq, zeros(3, NB)];
end