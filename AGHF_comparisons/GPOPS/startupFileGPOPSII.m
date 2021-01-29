%% Change path to GPOPS main directory here:

main_path = '/home/enninful/Documents/GPOPS-II-Distribution';
% main_path = '/home/cesarch/installs/GPOPS-II-Distribution';

%%
addpath(genpath(pwd))
addpath(strcat(main_path,'/lib/gpopsRPMIntegration/gpopsSnoptRPMI/'));
addpath(strcat(main_path,'/lib/gpopsRPMIntegration/gpopsIpoptRPMI/'));
addpath(strcat(main_path,'/lib/gpopsRPMIntegration/'));
addpath(strcat(main_path,'/lib/gpopsRPMDifferentiation/gpopsSnoptRPMD/'));
addpath(strcat(main_path,'/lib/gpopsRPMDifferentiation/gpopsIpoptRPMD/'));
addpath(strcat(main_path,'/lib/gpopsRPMDifferentiation/'));
addpath(strcat(main_path,'/lib/gpopsFiniteDifference/'));
addpath(strcat(main_path,'/lib/gpopsAutomaticScaling/'));
addpath(strcat(main_path,'/lib/gpopsMeshRefinement/'));
addpath(strcat(main_path,'/lib/gpopsCommon/'));
addpath(strcat(main_path,'/gpopsUtilities/'));
addpath(strcat(main_path,'/license/'));
addpath(strcat(main_path,'/nlp/ipopt/'));
addpath(strcat(main_path,'/nlp/ipopt/'));
addpath(strcat(main_path,'/matt-weinstein-adigator-47059cc'));