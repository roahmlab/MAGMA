% GETD_DOT_CRB_CODER_SCRIPT   Generate MEX-function getD_dot_crb_coder_mex from
%  getD_dot_crb_coder.
% 
% Script generated from project 'getD_dot_crb_coder.prj' on 19-Dec-2023.
% 
% See also CODER, CODER.CONFIG, CODER.TYPEOF, CODEGEN.

%% Create configuration object of class 'coder.MexCodeConfig'.
cfg = coder.config('mex');
cfg.TargetLang = 'C++';
cfg.GenerateReport = true;
cfg.ReportPotentialDifferences = false;

%% Define argument types for entry-point 'getD_dot_crb_coder'.
ARGS = cell(1,1);
ARGS{1} = cell(8,1);
ARGS{1}{1} = coder.typeof(0);
ARG_1 = coder.typeof('X',[1 Inf],[0 1]);
ARGS{1}{2} = coder.typeof({ARG_1}, [1 Inf],[0 1]);
ARG_2 = coder.typeof(0,[6 6]);
ARGS{1}{3} = coder.typeof({ARG_2}, [1 Inf],[0 1]);
ARGS{1}{4} = coder.typeof(0,[1 Inf],[0 1]);
ARG_3 = coder.typeof(0,[6 6]);
ARGS{1}{5} = coder.typeof({ARG_3}, [1 Inf],[0 1]);
ARG_4 = coder.typeof(0);
ARGS{1}{6} = coder.typeof({ARG_4}, [1 Inf],[0 1]);
ARGS{1}{7} = coder.typeof(0,[Inf Inf],[1 1]);
ARGS{1}{8} = coder.typeof(0,[Inf Inf],[1 1]);

%% Invoke MATLAB Coder.
codegen -config cfg -d ../codegen/mex/getD_dot_crb_coder getD_dot_crb_coder -args ARGS{1}

