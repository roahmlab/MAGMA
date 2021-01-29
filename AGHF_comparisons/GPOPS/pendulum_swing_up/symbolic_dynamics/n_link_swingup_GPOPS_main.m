%GPOPS Optimal control formulation to drive n_link robot arm to upright
%position
%Written by Challen Enninful Adu 12/20/2023

clear all; clc

%Set number of links you wnat the pendulum to have
linkno=2;

%Choose if you want to use pinnochio for dynamics or symbolic dynamics

%-------------------------------------------------------------------------%
%------------------ Provide Auxiliary Data for Problem -------------------%
%-------------------------------------------------------------------------%

%Import n link walker agent
A =  N_link_Acrobot(linkno,'verbose',10) ;

auxdata.state_indices=A.joint_state_indices;
auxdata.speed_indices=A.joint_speed_indices; 
% auxdata.l=A.link_sizes(1,1); %get the link lengths from model definition
% auxdata.m=0.5; %set mass in kq for the pendulum model
auxdata.l=1; %get the link lengths from model definition
auxdata.m=1; %set mass in kq for the pendulum model
auxdata.linkno=A.n_links_and_joints; %determine the number of links to be able to choose dynamics and bounds

xftemp=zeros(1,2*linkno-1);
auxdata.desired_xf=[pi/2,xftemp];

%-------------------------------------------------------------------------%
%----------------- Provide All Bounds for Problem ------------------------%
%-------------------------------------------------------------------------%
t0 = 0;
tf = 2;
x0=[-pi/2,xftemp]; %[th1,th2,th...,dth1,dth2,dth...]
xf = auxdata.desired_xf;
xMin = -inf*ones(1,2*linkno);
xMax = inf*ones(1,2*linkno);
uMin = -6*ones(1,linkno);
uMax = +6*ones(1,linkno);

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
bounds.phase.control.lower = -6 + 0*uMin; 
bounds.phase.control.upper = 6 + 0*uMax;
bounds.phase.integral.lower = 0;
bounds.phase.integral.upper = inf;


%-------------------------------------------------------------------------%
%---------------------- Provide Guess of Solution ------------------------%
%-------------------------------------------------------------------------%
guess.phase.time     = [t0; tf]; 
guess.phase.state    = [x0; xf];
guess.phase.control  = [uMin; uMax];
% guess.phase.control  = 0*[uMin; uMax]+[-1,1];
guess.phase.integral = 0;

%-------------------------------------------------------------------------%
%----------Provide Mesh Refinement Method and Initial Mesh ---------------%
%-------------------------------------------------------------------------%
mesh.method          = 'hp-LiuRao-Legendre';
mesh.tolerance       = 1e-4;
mesh.maxiterations   = 30;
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
setup.functions.continuous           = @nlinkContinuous;
setup.functions.endpoint             = @nlinkEndpoint;
setup.displaylevel                   = 2;
setup.bounds                         = bounds;
setup.guess                          = guess;
setup.mesh                           = mesh;
setup.nlp.solver                     = 'ipopt';
setup.nlp.snoptoptions.tolerance     = 1e-5;
setup.nlp.ipoptoptions.linear_solver = 'ma57';
setup.nlp.ipoptoptions.tolerance     = 1e-5;
setup.derivatives.supplier           = 'adigator';
setup.derivatives.derivativelevel    = 'second';
setup.method                         = 'RPM-Differentiation';
setup.auxdata                         = auxdata;

%-------------------------------------------------------------------------%
%---------------------- Solve Problem Using GPOPS2 -----------------------%
%-------------------------------------------------------------------------%
tic
output = gpops2(setup);
toc
