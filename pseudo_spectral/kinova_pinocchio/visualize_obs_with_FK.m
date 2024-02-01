clear all;
% close all;
clc;

%% Add necessary paths
addpath(genpath('../AGHF_pinnochio'))
addpath("cheb_helper_functions/");
% addpath("double_pendulum_pinocchio/double_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
% addpath("sym_dynamics_pendulum/");

%addpath_recurse("spatial_v2/") add this path for create_model_from_urdf
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio')

%% Setup trials
trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_obstacles';

try
    current_path = pwd;
%     csv_name = 'kinova_no_obs_grid_search_selected_set_all_worlds_table';
%     csv_name = 'kino_coarse_gs_obstacles.csv';
    csv_name = 'kino_coarse_quickrun_obstacles';
    cd(trials_path);
    csv_data = readtable(csv_name);
    cd(current_path);
    t1 = zeros(height(csv_data),1); 
    csv_data = [csv_data, table(t1, 'VariableNames', {'norm_u2'}),...
        table(t1, 'VariableNames', {'norm_u2_start'})];
catch
    csv_data = [];
end
addpath(genpath(trials_path));
logdir = dir(trials_path);

idxs = [];
num_files = 0;
for i = 1:length(logdir)
    if endsWith(logdir(i).name,'pkl')
        idxs = [idxs,i];
        num_files = num_files+1;
    end
end
%% initialization

file_idx = 9;
filename = [logdir(idxs(file_idx)).folder,'/',logdir(idxs(file_idx)).name];

fp_urdf = "../AGHF_comparisons/urdfs/kinova.urdf";
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

fid = py.open(filename,'rb');
data = py.pickle.load(fid);
if isa(data, 'py.list')
    data = cell(data); 
    data = data{1};
end
n_obstacles = double(data{'n_obstacles'});
NB = double(data{'NB'});
x0 = double(data{'x0'});
xf = double(data{'xf'});
obstacles = double(data{'obstacles'});
aps_ini = double(data{'init_coeff'});
aps_sol_full = double(data{'sol'});
aps_sol = aps_sol_full(end,:);
N = double(data{'N'});

aps_helper_ini = reshape( aps_ini, N-1, NB * 2 );
aps_helper_fin = reshape( aps_sol, N-1, NB * 2);
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
psv_ini = [ xf'; aps_helper_ini; x0' ];
psv_fin = [ xf'; aps_helper_fin; x0' ];

%% change this to choose initial or final solution

q = psv_fin(:, 1 : NB);
%% visualize joint trajectories
positions = cell(1, model.NB);
positions_in_collison = cell(1, model.NB);

% positions{1:end} = zeros(3, size(q,1));

for j = 1:size(q,1)
    positions{j} = zeros(3, model.NB);
    positions_in_collison{j} = zeros(3, model.NB);
    for i = 1:model.NB
        [~, positions{j}(:,i)] = spatialForwardKinematics(model, q(j,:)', i, 0);
        obs_dist_mat = (obstacles(:,1:3)'-positions{j}(:,i))'*(obstacles(:,1:3)'-positions{j}(:,i));
        obs_dist = diag(obs_dist_mat);
        if any(obs_dist <= (obstacles(:,4).^2)) 
            positions_in_collison{j}(:,i) = 1;
        end
    end
end


figure; view(3); axis equal;
hold on;
for i = 1:size(obstacles, 1)
    draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
end
for j = 1:size(q,1)
    if any(positions_in_collison{j} == 1)
        plot3(positions{j}(1,:), positions{j}(2,:), positions{j}(3,:), '-k');
    else
        plot3(positions{j}(1,:), positions{j}(2,:), positions{j}(3,:), '-g');
    end
end

%% 



%%
function h = draw_sphere(center, radius) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', 0.3, 'EdgeAlpha', 0.01);
end








