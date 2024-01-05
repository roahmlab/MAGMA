%GPOPS Optimal control formulation to drive n_link robot arm to upright
%position
%Written by Challen Enninful Adu 12/22/2023

clear all; clc

%add path to pinnochio
addpath(genpath('/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio'))

%Set number of links you wnat the pendulum to have
linkno=7;

%Choose if you want to use pinnochio for dynamics or symbolic dynamics

%-------------------------------------------------------------------------%
%------------------ Provide Auxiliary Data for Problem -------------------%
%-------------------------------------------------------------------------%

%Import pendulum urdf with linkno number of bodies

urdf_filename = '/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_comparisons/GPOPS/util/urdfs/kinova-gen3/kinova.urdf';

auxdata.urdf_filename = urdf_filename;
auxdata.linkno=linkno; %determine the number of links to be able to choose dynamics and bounds

auxdata.desired_xf=[-4.66, -2.41, 2*pi, 1.68, 5.87, -2.23, -0.149,...
                                -3.102, -0.854, -6.6, -1.06, 3.599, -3.55, 3.287]; %[th1,th2,..th7,dth1...,dth7]
                            
xtemp = -inf*ones(1,7);

%-------------------------------------------------------------------------%
%----------------- Provide All Bounds for Problem ------------------------%
%-------------------------------------------------------------------------%
t0 = 0;
tf = 2;
x0=[-1,-1,-1,-1,-1,-1,-1,...
           -2.49, 0.17, 5.449, -10.67, 3.74, -1.465, 2.423]; %[th1,th2,..th7,dth1...,dth7]
xf = auxdata.desired_xf;
xMin = [-1e19, -2.41, -1e19, -2.66, -1e19,-2.23,-1.19,xtemp];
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
setup.functions.continuous           = @kinovaContinuous_pino;
setup.functions.endpoint             = @kinovaEndpoint_pino;
setup.displaylevel                   = 2;
setup.bounds                         = bounds;
setup.guess                          = guess;
setup.mesh                           = mesh;
setup.nlp.solver                     = 'ipopt';
setup.nlp.snoptoptions.tolerance     = 1e-5;
setup.nlp.ipoptoptions.linear_solver = 'ma57';
setup.nlp.ipoptoptions.tolerance     = 1e-5;
setup.derivatives.supplier           = 'sparseCD';
setup.derivatives.derivativelevel    = 'second';
setup.method                         = 'RPM-Differentiation';
setup.auxdata                         = auxdata;

%-------------------------------------------------------------------------%
%---------------------- Solve Problem Using GPOPS2 -----------------------%
%-------------------------------------------------------------------------%
tic
output = gpops2(setup);
toc
