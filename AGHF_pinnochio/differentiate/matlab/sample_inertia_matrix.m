clear; clc;

% robot_name = 'kinova';
robot_name = 'iiwa14_no_collision';
% robot_name = 'fetch_arm_reduced';

model = create_model_from_urdf([robot_name, '.urdf']);

sampleNum = 5 ^ (model.NB - 1);

%%
% q = rand(model.NB, sampleNum) * 2 * pi - pi;
uniformSampleArray = linspace(-pi, pi, 5 + 1);
uniformSampleArray = uniformSampleArray(1:end-1);
[X1, X2, X3, X4, X5, X6] = ndgrid(uniformSampleArray, uniformSampleArray, uniformSampleArray, uniformSampleArray, uniformSampleArray, uniformSampleArray);
q_valid = [reshape(X1, [], 1)'; 
           reshape(X2, [], 1)'; 
           reshape(X3, [], 1)'; 
           reshape(X4, [], 1)';
           reshape(X5, [], 1)';
           reshape(X6, [], 1)'];

coef = zeros(model.NB, model.NB, 5 ^ (model.NB - 1));

%%
A = zeros(sampleNum, 5 ^ (model.NB - 1));
b = zeros(sampleNum, model.NB, model.NB);

parfor i = 1:sampleNum
    A(i,:) = generate_cossin_basis(q_valid(:,i));
    [b(i,:,:), ~] = differentiate_FDcrb(model, [0; q_valid(:,i)], zeros(model.NB,1));
end

%%
for mi = 1:model.NB
    for mj = 1:mi
        fprintf('Row: %d, Column: %d\n', mi, mj);

        coef(mi, mj, :) = A \ squeeze(b(:,mi,mj));

        if mi ~= mj
            coef(mj, mi, :) = coef(mi, mj, :);
        end
        
        fprintf('    Accuracy: %e\n', norm(A * squeeze(coef(mi, mj, :)) - squeeze(b(:,mi,mj))));
    end
end

save([robot_name, '_coefficients.mat'], 'coef');
