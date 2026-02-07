% A script to post process the data obtained from the AGHF Kinova runs

%% Add necessary things to path
addpath(genpath('../AGHF_pinnochio'))
addpath("cheb_helper_functions/");
% addpath("double_pendulum_pinocchio/double_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
% addpath("sym_dynamics_pendulum/");

%addpath_recurse("spatial_v2/") add this path for create_model_from_urdf
addpath(genpath('../AGHF_comparisons/urdfs/'));
addpath('../AGHF_pinnochio/differentiate/pinocchio')

%% Set up trials
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/exp_kino_no_obs';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/gs_kinova_NMT_no_barrier/gs_kinova_NMT_no_barr';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/gs_kinova_NMT_no_barr.tar (1)/gs_kinova_NMT_no_barr';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kinova_no_obs_grid_search_all_worlds/kinova_no_obs_grid_search_selected_set_all_worlds';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_gs_obstacles';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_obstacles';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_obstacles_varying_tau_parallel';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_single_obstacle';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/debugging';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_single_obstacle.tar (1)/kino_coarse_quickrun_single_obstacle';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_1_and_5_obstacles';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/kino_coarse_quickrun_1_and_5_obstacles_v2/kino_coarse_quickrun_1_and_5_obstacles';
trials_path = 'kinova_pinocchio/kinova_pickle_trials/pendulum_swingup_mini_batch';

try
    current_path = pwd;
%     csv_name = 'kinova_no_obs_grid_search_selected_set_all_worlds_table';
%     csv_name = 'kino_coarse_gs_obstacles.csv';
%     csv_name = 'kino_coarse_quickrun_obstacles';
%     csv_name = 'kino_coarse_quickrun_obstacles_varying_tau';
%     csv_name = 'kino_coarse_quickrun_single_obstacle';
%     csv_name = 'kino_coarse_quickrun_single_obstacle_fixed';
%     csv_name = 'kino_coarse_quickrun_1_and_5_obstacles';
%     csv_name = 'kino_coarse_quickrun_1_and_5_obstacles_v2';
    csv_name = 'pendulum_swingup_mini_batch';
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

%% Start to log pickle files stuff

idxs = [];
num_files = 0;
for i = 1:length(logdir)
    if endsWith(logdir(i).name,'pkl')
        idxs = [idxs,i];
        num_files = num_files+1;
    end
end

dt = 1e-4; 
t = (-1:dt:1)';
norm_u = zeros(num_files,1000);

%% Start for loop
tic
for i = 1:num_files
    %% load data from pickles
    filename = [logdir(idxs(i)).folder,'/',logdir(idxs(i)).name];
    filename_in_csv = logdir(idxs(i)).name;
    csv_idx = find(strcmp(filename_in_csv,csv_data.file_name));
    if csv_data.cout_ini(csv_idx) == Inf
        norm_u(i,:) = -1;
        csv_data.norm_u2_start(csv_idx) = norm_u(i,1);
        csv_data.norm_u2(csv_idx) = norm_u(i,1);
        continue
    end

    fid = py.open(filename,'rb');
    data = py.pickle.load(fid);
    if isa(data, 'py.list')
        data = cell(data); 
        data = data{1};
    end
    N = double(data{'N'});
    NB = double(data{'NB'});
    x0 = double(data{'x0'});
    xf = double(data{'xf'});
    s_span = double(data{'s_span'});

    try
        sol = double(data{'sol'});
        sol_short = [sol(1,:);sol(end,:)];
        s_span_short = [s_span(1);s_span(end)];
        sol = sol_short; %% skip beginning and end 
    catch
        norm_u(i,:) = -1;
        continue
    end

%     D = double(data{'D'});

    syms r % time
    syms c [N, 1] %
    
    q = matlabFunction(chebyshevT([ 0 : N ], r));
    q_mat = apply_func_to_vector(q, t);
    
    state_dim = length(x0);
    switch state_dim
        case 2
            urdf_fn = 'pen-1.urdf';
        case 4
            urdf_fn = 'pen-2.urdf';
        case 6
            urdf_fn = 'pen-3.urdf';
        case 8
            urdf_fn = 'pen-4.urdf';
        case 10
            urdf_fn = 'pen-5.urdf';
    end
    
    for jj = 1:size(sol,1)
        fprintf('On trial %d , Sol index %d \n',i,jj)
        aps = sol(jj,:);
        % aps is a column vector whose elements are q1, q2, q1dot, q2dot
        aps_helper = reshape( aps, N-1, NB * 2 );
        % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
        x = [ xf'; aps_helper; x0' ];
    
        %% Get xdot for the nodes
        chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
        D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
        % D2 = D^2; %% use this to compute the second derivative
        % 
        xd = D * x;
        X_spec_t = zeros(2*NB,length(t));
        Xd_spec_t = zeros(2*NB,length(t));
        %% Extract control inputs
        q_mat_i = apply_func_to_vector(q, t);
        for ii = 1 : 2 * NB
            X_spec_t( ii, : ) = q_mat_i * chebinterp( x( :, ii ) );
            Xd_spec_t( ii, : ) = q_mat_i * chebinterp( xd( :, ii ) );
        end
        
        tau_rnea = differentiate_rnea_mex(which(urdf_fn),X_spec_t(1:NB,:),X_spec_t(NB+1:2*NB,:),Xd_spec_t(NB+1:2*NB,:));

        norm_u(i,jj) = sum( sum(tau_rnea.^2,1).*dt);

        if jj == 1
            csv_data.norm_u2_start(csv_idx) = norm_u(i,jj);
        else
            csv_data.norm_u2(csv_idx) = norm_u(i,jj);
        end

%         dt_vec = diff(t_fwd); 
%         test=sum(tau_rnea.^2,1).*[dt_vec;dt_vec(end)]';

        %% Forward simulate inputs to get solution
%         t_new = [-1 1];
%         lam_func = @(tau, y) ode_fwd_integrate_ana_u(tau, y, x, xd, q, t, urdf_fn);
%         options = odeset('RelTol', 1e-5, 'AbsTol', 1e-5);
%         fprintf("Started ode45 \n ");
%         [t_fwd, X_ode_fwd] = ode45(lam_func, t_new, x0, options);
%         fprintf("Finished ode45 \n ");
    end



end
toc

newfile_name = strcat(csv_name,'_norm_u2.csv');
writetable(csv_data,newfile_name)
