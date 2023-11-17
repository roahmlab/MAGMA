% GETD_DOT_CRB_CODER_2PEND_SCRIPT   Generate MEX-function
%  getD_dot_crb_coder_2pend_mex from getD_dot_crb_coder_2pend.
% 
% Script generated from project 'getD_dot_crb_coder_2pend.prj' on 18-Oct-2023.
% 
% See also CODER, CODER.CONFIG, CODER.TYPEOF, CODEGEN.

%% Create configuration object of class 'coder.MexCodeConfig'.
cfg = coder.config('mex');
cfg.GenerateReport = true;
cfg.ReportPotentialDifferences = false;

%% Define argument types for entry-point 'getD_dot_crb_coder_2pend'.
ARGS = cell(1,1);
ARGS{1} = cell(8,1);
ARGS{1}{1} = coder.typeof(0);
ARG_1 = coder.typeof('X',[1 2]);
ARGS{1}{2} = coder.typeof({ARG_1}, [1 2]);
ARG_2 = coder.typeof(0,[6 6]);
ARGS{1}{3} = coder.typeof({ARG_2}, [1 2]);
ARGS{1}{4} = coder.typeof(0,[1 2]);
ARG_3 = coder.typeof(0,[6 6]);
ARGS{1}{5} = coder.typeof({ARG_3}, [1 2]);
ARG_4 = coder.typeof(0);
ARGS{1}{6} = coder.typeof({ARG_4}, [1 2]);
ARGS{1}{7} = coder.typeof(0,[2 100]);
ARGS{1}{8} = coder.typeof(0,[2 100]);

%% Invoke MATLAB Coder.
codegen -config cfg getD_dot_crb_coder_2pend -args ARGS{1}

