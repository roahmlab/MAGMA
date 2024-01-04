function output = kinovaEndpoint_pino(input)

%     xf=input.phase.finalstate;
%     xref_f=input.auxdata.desired_xf;
%     Q=eye(length(xf));
%     output.objective = (xf-xref_f)*Q*(xf-xref_f)';
    
        cost = input.phase.integral;
        output.objective = cost;

end