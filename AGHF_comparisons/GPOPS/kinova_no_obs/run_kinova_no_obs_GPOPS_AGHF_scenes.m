%GPOPS Optimal control formulation to drive kinova to goal
%position
%Written by Challen Enninful Adu

clear all; clc

%add path to pinnochio
addpath(genpath('../../../../AGHF_pinnochio'))

%add path to scenarios and create log directpry object
addpath(genpath('../../kinova_saved_random_worlds'))
logdir = dir('../../kinova_saved_random_worlds');

%Set number of links you wnat the pendulum to have
linkno=7;

%generate plots
plot_flag = 0;

num_trials = 100;

% CHANGE THIS CHANGE THIS
% CHANGE THIS CHANGE THIS
START_IDX = 2;
% CHANGE THIS CHANGE THIS
% CHANGE THIS CHANGE THIS

for i = START_IDX: num_trials
    %% FIgure out what scenarios to load in
    fprintf('Solving GPOPS kinova for trial %d \n',i);
    trial_data = load(['trail_', num2str(i), '.mat']);
    world_data = load(['world_', num2str(i), '.mat']);
    
    %% create folder for saving results

    folder = 'kinova_no_obs_AGHF_GPOPS_worlds_comp';
    if ~exist(folder, 'dir')
        mkdir(folder);
    end



    %%
    %-------------------------------------------------------------------------%
    %------------------ Provide Auxiliary Data for Problem -------------------%
    %-------------------------------------------------------------------------%

    %Import pendulum urdf with linkno number of bodies

    urdf_filename = '../util/urdfs/kinova-gen3/kinova.urdf';

    auxdata.urdf_filename = urdf_filename;
    auxdata.linkno=linkno; %determine the number of links to be able to choose dynamics and bounds


    xtemp = -inf*ones(1,7);

    %-------------------------------------------------------------------------%
    %----------------- Provide All Bounds for Problem ------------------------%
    %-------------------------------------------------------------------------%
    t0 = 0;
    tf = 2;
    x0 = [trial_data.q(1,:),trial_data.q_d(1,:)]; %[th1,th2,..th7,dth1...,dth7]
    xf = [trial_data.q(end,:),trial_data.q_d(end,:)]; %[th1,th2,..th7,dth1...,dth7]
%     x0=[-1,-1,-1,-1,-1,-1,-1,...
%         -2.49, 0.17, 5.449, -10.67, 3.74, -1.465, 2.423]; %[th1,th2,..th7,dth1...,dth7]
%     xf = auxdata.desired_xf;
    xMin = [-100, -2.41, -100, -2.66, -100,-2.23,-1.19,xtemp];
%     xMin = [-1e19, -2.41, -1e19, -2.66, -1e19,-2.23,-1.19,xtemp];
    xMax = -xMin;
    uMin = [-56.7, -56.7, -56.7 ,-56.7,-29.4,-29.4,-29.4];
    uMax = -uMin;

    %-------------------------------------------------------------------------%
    %----------------------- Setup for Problem Bounds ------------------------%
    %-------------------------------------------------------------------------%
    bounds.phase.initialtime.lower = t0;
    bounds.phase.initialtime.upper = t0;
    bounds.phase.finaltime.lower = tf;
    bounds.phase.finaltime.upper = tf;
    bounds.phase.initialstate.lower = x0; 
    bounds.phase.initialstate.upper = x0;
    bounds.phase.state.lower = xMin;
    bounds.phase.state.upper = xMax;
    bounds.phase.finalstate.lower = xf; 
    bounds.phase.finalstate.upper = xf;
    bounds.phase.control.lower = uMin; 
    bounds.phase.control.upper = uMax;
    bounds.phase.integral.lower = 0;
    bounds.phase.integral.upper = inf;


    %-------------------------------------------------------------------------%
    %---------------------- Provide Guess of Solution ------------------------%
    %-------------------------------------------------------------------------%
    guess.phase.time     = [t0; tf]; 
    guess.phase.state    = [x0; xf];
    guess.phase.control  = [uMin; uMax];
    guess.phase.integral = 0;

    %-------------------------------------------------------------------------%
    %----------Provide Mesh Refinement Method and Initial Mesh ---------------%
    %-------------------------------------------------------------------------%
    mesh.method          = 'hp-LiuRao-Legendre';
    mesh.tolerance       = 1e-4;
    mesh.maxiterations   = 10;
    mesh.colpointsmin    = 10;
    mesh.colpointsmax    = 20;
    mesh.phase.colpoints = 4*ones(1,10);
    temp=0.08*ones(1,10);
    temp(end-1)=0.16;
    temp(end)=0.2;
    mesh.phase.fraction  = temp;

    %-------------------------------------------------------------------------%
    %------------- Assemble Information into Problem Structure ---------------%        
    %-------------------------------------------------------------------------%
    setup.name                           = 'N_Link_Problem';
    setup.functions.continuous           = @kinovaContinuous_pino;
    setup.functions.endpoint             = @kinovaEndpoint_pino;
    setup.displaylevel                   = 1;
    setup.bounds                         = bounds;
    setup.guess                          = guess;
    setup.mesh                           = mesh;
    setup.nlp.solver                     = 'ipopt';
    setup.nlp.snoptoptions.tolerance     = 1e-4;
    setup.nlp.ipoptoptions.linear_solver = 'ma57';
    setup.nlp.ipoptoptions.tolerance     = 1e-4;
    setup.nlp.ipoptoptions.maxiterations = 100;
    setup.derivatives.supplier           = 'sparseCD';
    setup.derivatives.derivativelevel    = 'second';
    setup.method                         = 'RPM-Differentiation';
    setup.auxdata                         = auxdata;

    %-------------------------------------------------------------------------%
    %---------------------- Solve Problem Using GPOPS2 -----------------------%
    %-------------------------------------------------------------------------%

    output = gpops2(setup);
   

    %% Plot Optimization solution and forward simulated solution

    if plot_flag  
        t_int = output.result.solution.phase.time;
        u_arr = output.result.solution.phase.control;
        x_arr = output.result.solution.phase.state;
        ode_func = @(tau, x) pino_dynamics(tau, x, u_arr.',t_int,urdf_filename);
        options_soln = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
        [t_fwd, x_fwd] = ode15s(ode_func, t_int, x0, options_soln);
    
        figure
        for i = 1:2*linkno
            if mod(i,2)
                subplot(linkno,2,i)
                plot(t_int,x_arr(:,i)); hold on; plot(t_fwd,x_fwd(:,i));
                state_str = strcat('q',num2str(round(i/2)));
                legend('Opt Solution','Forward Simulated'); xlabel('Time(s)'); ylabel(state_str)
                title(state_str)
            else
                subplot(linkno,2,i)
                plot(t_int,x_arr(:,i)); hold on; plot(t_fwd,x_fwd(:,i));
                state_str = strcat('dq',num2str(round(i/2)));
                legend('Opt Solution','Forward Simulated'); xlabel('Time(s)'); ylabel(state_str)
                title(state_str)
            end

        end

    end

    %% Save result
    time_stamp = datestr(datetime('now'), 'yyyy-mm-dd_HH-MM-SS');

    %make sure year says 2024, in case we need to rewind time to make GPOPS work
    if ~isequal(time_stamp(1:4),'2024')
        time_stamp(1:4) = '2024';
    end
    base_title = strcat('GPOPS_kinova_no_obs_','world_',num2str(i),'_',time_stamp);

    fn = sprintf('%s_IPOPTtol=%s_meshtol=%s.mat', ...
            base_title, num2str(setup.nlp.ipoptoptions.tolerance), num2str(mesh.tolerance));
    fp = fullfile(folder, fn);
    save(fp,'output','bounds','setup','mesh','auxdata','guess','time_stamp')

end

