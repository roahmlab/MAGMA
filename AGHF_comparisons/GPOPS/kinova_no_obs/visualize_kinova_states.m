clear all; close all;

%% Setup robot and view robot in home position
%add path to pinnochio
addpath(genpath('/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio'))

%import robot rigitdBodyTree object
robot = importrobot('kinova.urdf');

%view robot from URDF
show(robot)

%show link and joint details of robot
showdetails(robot)

%setup robot configuration
config = homeConfiguration(robot);

%% View robot in trajectory optimization configs

%Setup array of robot positions and velocities passed in trajectory optimization
x0=[-1,-1,-1,-1,-1,-1,-1,...
    -2.49, 0.17, 5.449, -10.67, 3.74, -1.465, 2.423]; %[th1,th2,..th7,dth1...,dth7]

xf=[-4.66, -2.41, 2*pi, 1.68, 5.87, -2.23, -0.149,...
    -3.102, -0.854, -6.6, -1.06, 3.599, -3.55, 3.287]; %[th1,th2,..th7,dth1...,dth7]

config_x0 = config;
config_xf = config;
%loop through and update joint positions based on x0 and xf
for i = 1:length(config_x0)
    config_x0(i).JointPosition = x0(i);
    config_xf(i).JointPosition = xf(i);
end

%view robot in x0 and xf configs
figure
show(robot,config_x0)
title('x0')

figure
show(robot,config_xf)
title('xf')

