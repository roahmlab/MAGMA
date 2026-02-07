% This code was generated using ADiGator version 1.4
% ©2010-2014 Matthew J. Weinstein and Anil V. Rao
% ADiGator may be obtained at https://sourceforge.net/projects/adigator/ 
% Contact: mweinstein@ufl.edu
% Bugs/suggestions may be reported to the sourceforge forums
%                    DISCLAIMER
% ADiGator is a general-purpose software distributed under the GNU General
% Public License version 3.0. While the software is distributed with the
% hope that it will be useful, both the software and generated code are
% provided 'AS IS' with NO WARRANTIES OF ANY KIND and no merchantability
% or fitness for any purpose or application.

function output = nlinkEndpoint_pinoADiGatorGrd(input)
global ADiGator_nlinkEndpoint_pinoADiGatorGrd
if isempty(ADiGator_nlinkEndpoint_pinoADiGatorGrd); ADiGator_LoadData(); end
Gator1Data = ADiGator_nlinkEndpoint_pinoADiGatorGrd.nlinkEndpoint_pinoADiGatorGrd.Gator1Data;
% ADiGator Start Derivative Computations
%User Line: %     xf=input.phase.finalstate;
%User Line: %     xref_f=input.auxdata.desired_xf;
%User Line: %     Q=eye(length(xf));
%User Line: %     output.objective = (xf-xref_f)*Q*(xf-xref_f)';
cost.dv = input.phase.integral.dv; cost.f = input.phase.integral.f;
%User Line: cost = input.phase.integral;
output.objective.dv = cost.dv; output.objective.f = cost.f;
%User Line: output.objective = cost;
output.objective.dv_size = 11;
output.objective.dv_location = Gator1Data.Index1;
end


function ADiGator_LoadData()
global ADiGator_nlinkEndpoint_pinoADiGatorGrd
ADiGator_nlinkEndpoint_pinoADiGatorGrd = load('nlinkEndpoint_pinoADiGatorGrd.mat');
return
end