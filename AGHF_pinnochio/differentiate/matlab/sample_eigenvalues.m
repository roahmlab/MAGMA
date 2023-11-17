clear; clc;

model = create_model_from_urdf('Kinova_Grasp_w_Tray.urdf');
model.transmissionInertia = {8.03, 11.9962024615303644, 9.0025427861751517, 11.5806439316706360, 8.4665040917914123, 8.8537069373742430, 8.8587303664685315};

sampleNum = 1e7;
minEigen = zeros(sampleNum,1);

lb = [-pi,  -2.41,  -pi,  -2.66,  -pi,  -2.23,  -pi ]';
ub = [pi,  2.41,  pi,  2.66,  pi,  2.23,  pi ]';

% use random samples for now
qrand = rand(model.NB, sampleNum) .* (ub - lb) + lb;

% for i = 1:sampleNum
parfor i = 1:sampleNum
    [H, ~] = differentiate_FDcrb(model, qrand(:,i), zeros(model.NB,1));
    E = eig(H);
    minEigen(i) = min(E);
end