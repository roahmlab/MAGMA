clear; clc;

uncertainty_mcI.um = 0.03;
uncertainty_mcI.uc = 0.03;
uncertainty_mcI.uI = 0.03;

% model = create_model_from_urdf('digit_model_arm_fixed_left_pinned_simplified.urdf', 'x');
% model = create_model_from_urdf('cassie_Lpinned.urdf', 'x');
% model = create_model_from_urdf('rabbit_pinned.urdf', 'y');
model = create_model_from_urdf('kinova.urdf');
% model = rabbit;
% model = vee;

model = filter_Xtree_zero(model);

q = 2*pi*rand(model.NB,1);
qd = 2*pi*rand(model.NB,1);
% q = sym('q',[model.NB,1],'real');
% qd = sym('qd',[model.NB,1],'real');
% q = infsup(q - e, q + e);
% qd = infsup(zeros(model.NB,1),0.2*ones(model.NB,1));

tic;
[H, C, dHdq, dCdx, ddHddq, ddCddx] = differentiate_FDcrb(model, q, qd);
toc;


