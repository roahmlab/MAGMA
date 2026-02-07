close all; clear; clc;

%%
model = create_model_from_urdf('kinova.urdf');

q = 2*pi*rand(model.NB,1);
qd = 2*pi*rand(model.NB,1);

options = optimoptions('fmincon','SpecifyObjectiveGradient',false, 'CheckGradients', false);
q0 = -pi * ones(model.NB,1) + 2 * pi * rand(model.NB,1);
ms = MultiStart('UseParallel', true, 'Display', 'off');
%         gs = GlobalSearch(ms);
%         gs.NumTrialPoints = 10000;

Lipstchz_constant = zeros(model.NB, model.NB, model.NB);

%%
for mi = 1:1
    for mj = 1:1
        for qi = 2:model.NB
            problem = createOptimProblem('fmincon','x0',q0,...
                                         'objective',@(q)cost(model, q, qi, mi, mj),...
                                         'lb',-pi * ones(model.NB,1),...
                                         'ub',pi * ones(model.NB,1),...
                                         'options',options);

            [globalMinimum, fval] = run(ms, problem, 10000);

            Lipstchz_constant(mi, mj, qi) = sqrt(-fval);
        end
    end
end

%%
function [f, df] = cost(model, q, qi, mi, mj)
    [~, ~, dHdq, ~, ddHddq, ~] = differentiate_FDcrb(model, q, zeros(model.NB,1));
    
%     f = -dHdq(mi, mj, qi) ^ 2;
%     df = 2 * dHdq(mi, mj, qi) * squeeze(ddHddq(mi, mj, :, qi));
    f = -ddHddq(mi, mj, qi, 2) ^ 2;
    df = [];
end
