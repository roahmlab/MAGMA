% Generate random configurations for 1 - 5 link pendulums
% By random we mean initial and final positions
% Store them in xlink_saved_config
% Then crocoddyl, gpops, ps-aghf, pdepe-sym, pdepe-pino will run on them

clear all;
clc;
close all;

number_of_instances = 100;
