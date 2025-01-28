
addpath(genpath('../../urdfs'))
addpath('waiter_utils/')
addpath('RAPTOR_data/')
addpath(genpath('../../../AGHF_pinnochio/spatial_v2'))
addpath(genpath('../../../AGHF_pinnochio/differentiate/matlab/helper_functions'))

export_for_hardware = 1; % flag for whether to export coefficients to track on hardware
hardware_base_joint_offset = 1; % flag for whether to offset base joint angles

% fp_urdf = '../../urdfs/kinova_waiter/Kinova_Grasp_w_Tray.urdf';
fp_urdf = '../../urdfs/kinova_waiter/Kinova_Grasp_w_Tray_Gripper.urdf';

rnea_urdf = 'kinova_grasp_og_altered_obj_fixedjoints.urdf';
robot = importrobot('kinova_grasp_og_altered_obj_fixedjoints.urdf');
% robot = importrobot('kinova_grasp_og_altered_obj.urdf');
% robot = importrobot("Kinova_Grasp_w_Tray.urdf");
% robot = importrobot("Kinova_Grasp_URDF.urdf");

% traj_filename = 'trajectory-AGHF-kinova-waiter_onlycontact_cons.txt';
traj_filename = 'trajectory-AGHF-kinova-waiter.txt';
% traj_filename = 'trajectory-AGHF-kinova-waiter_24-acc-vel-all_terminal-contact-input-cons_mass=0.5_r=0.03.txt';
[q, qd, qdd, u] = parse_trajectory(traj_filename);

%% Run RNEA at finer points to get more accurate control inputs
% model = create_model_from_urdf(rnea_urdf);
% tau = zeros(size(q));
% for i = 1: size(q,2)
%     tau(:,i) = ID( model, q(:,i), qd(:,i), qdd(:,i) );
% end

%% offset base joint for hardware if needed
if hardware_base_joint_offset
    q(1,:) = q(1,:) - 0.8;
end


%% Verify the bezier fit
degree = 10;
plot_on = 0;
t_total = 4;
t = linspace(0,t_total,length(q));
t_finer = linspace(0,t_total,100);

% init_cons = 1 if you want to constrain the initial position, init_cons = 2 if you
% want to constrain the initial velocity, init_cons = 0 if no constraints
% same setup for fin_cons
init_cons = 3;
fin_cons = 3;
coeffs = zeros((degree+1-init_cons-fin_cons)*size(q,2),1);
q_fitted_arr = zeros(size(q,1), length(t_finer));

[coeffs, q_fitted_arr, qd_fitted_arr, qdd_fitted_arr,u_fitted_arr full_coeffs] = fit_and_plot_bezier_traj(t,q,qd,qdd,u,t_finer,degree,init_cons, fin_cons);


% for i = 1:size(q,1)
%     subplot(3,3,i)
% 
%     [P, evalBezier, evalAtT] = fit_bezier(t, q(i,:), degree, plot_on);
% 
%     P_dim = length(P);
%     % Evaluate the fitted curve at the original points
%     q_fitted = evalAtT(t_finer);
%     q_fitted_arr(i,:) = q_fitted;
%     coeffs((degree+1 - init_cons - fin_cons)*(i-1) + 1 : (degree+1 - init_cons -  fin_cons)*(i), 1) = P(init_cons+1:(P_dim-fin_cons));
% 
%     % Plot original data and fitted curve
%     plot(t, q(i,:), 'o', t_finer, q_fitted, '-');
%     legend('Original Data', 'Bezier Fit');
%     yname = strcat('q',num2str(i));
%     xlabel('t'); ylabel(yname);
% 
% end

if export_for_hardware
    % prepend the degree to the coefficients and output in a .txt file
    output_matrix = [degree;full_coeffs.q];

    % Export to a text file named 'output.txt'
    writematrix(output_matrix, 'RAPTOR_WAITR_traj_looptoloop_28.txt');
end

%% Visualize trajectory and save as video

video_name = 'AGHF_WAITR_traj';
fp_video = fullfile( "visualizations/", video_name);
idx = 0;

video_name_base = video_name;
name_length = length(char(fp_video));
[parentPath, ~, ~] = fileparts(fp_video);
searchPattern = fullfile(parentPath, [video_name '.*']);
files = dir(searchPattern);

% auto update name if the video already exists so you dont overwrite
while ~isempty(files)
    idx = idx + 1;
    video_name = strcat(video_name_base,'_',num2str(idx));

    searchPattern = fullfile(parentPath, [video_name '.*']);
    files = dir(searchPattern);
end

fp_video = fullfile( "visualizations/", video_name);

% figure;
% visualize_trajectory(q,fp_urdf,t_total,fp_video)
visualize_trajectory(q_fitted_arr,fp_urdf,t_total,fp_video)


%% Look at jacobians
% mu_s = 0.7;
% R = 0.3;
% g = 9.81;
% 
% % minimum velocity to maintain contact during loop-to-loop
% v_ee = sqrt((g*R)/mu_s);
% 
% q = homeConfiguration(robot);
% q(2).JointPosition = -0.60;
% q(4).JointPosition = 1.60;
% q(6).JointPosition = 0.50;
% q(7).JointPosition = pi;
% show(robot,q)
% 
% J = geometricJacobian(robot,q,'waiter_tray_link');
% 
% J.'*[0; 0; 0; 0; v_ee; 0]