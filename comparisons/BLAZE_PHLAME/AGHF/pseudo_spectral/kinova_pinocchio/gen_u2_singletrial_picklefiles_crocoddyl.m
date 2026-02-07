% A script to post process the data obtained from the AGHF Kinova runs

% trials_path = 'kinova_pinocchio/kinova_pickle_trials/exp_kino_no_obs';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/gs_kinova_NMT_no_barrier/gs_kinova_NMT_no_barr';
% trials_path = 'kinova_pinocchio/kinova_pickle_trials/gs_kinova_NMT_no_barr.tar (1)/gs_kinova_NMT_no_barr';
% trials_path = '/home/enninful/Desktop/Mich_PhD/AGHF/pseudo_spectral/kinova_pinocchio/kinova_pickle_trials/croco_kinova_no_obs_all_worlds/expe_kinova_no_obs';
trials_path = 'kinova_pinocchio/kinova_pickle_trials/expe_pendulum_swingup_small_batch';
%note that for the initial set of files in
%'kinova_pickle_trials/croco_kinova_no_obs_all_worlds/expe_kinova_no_obs'
%they say .mat but they are actually pickle files

addpath(genpath(trials_path));
logdir = dir(trials_path);

%% Start to log pickle files stuff

%note that for the initial set of files in 
idxs = [];
num_files = 0;
for i = 1:length(logdir)
    if endsWith(logdir(i).name,'mat') || endsWith(logdir(i).name,'pkl')
        idxs = [idxs,i];
        num_files = num_files+1;
    end
end

norm_u = zeros(num_files,1);

%% Generate table to store stuff in csv
try
    current_path = pwd;
%     csv_name = 'croco_kinova_no_obs_all_worlds';
    csv_name = 'croco_pendulum_swingup_small_batch';
    filenames = strings(num_files,1);
    solve_time = zeros(num_files,1); 
    norm_u2 = zeros(num_files,1);
    dt = zeros(num_files,1);
    csv_data = table(filenames, dt, solve_time, norm_u2);

catch
    csv_data = [];
end

%% Start for loop
tic
for i = 1:num_files
    fprintf('On trial %d \n',i)
    %% load data from pickles
    filename = [logdir(idxs(i)).folder,'/',logdir(idxs(i)).name];
    filename_in_csv = logdir(idxs(i)).name;

    fid = py.open(filename,'rb');
    data = py.pickle.load(fid);
    if isa(data, 'py.list')
        data = cell(data); 
        data = data{1};
    end
    N = double(data{'N'});
    u = double(data{'U'});
    dt = double(data{'dt'});
    t_solve = double(data{'t_solve'});

    urdf_fn = 'kinova.urdf';
    u = u'; %to make u = NBxNt matrix

    norm_u(i) = sum( sum(u.^2,1).*dt);


    csv_data.filenames(i) = filename_in_csv;
    csv_data.dt(i) = dt;
    csv_data.solve_time(i) = t_solve;
    csv_data.norm_u2(i) = norm_u(i);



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
toc

newfile_name = strcat(csv_name,'_norm_u2.csv');
writetable(csv_data,newfile_name)
