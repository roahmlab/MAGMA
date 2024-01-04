function phaseout = nlinkContinuous_pino(input)

x = input.phase.state;
u = input.phase.control;

linkno=input.auxdata.linkno;
urdf_filename = input.auxdata.urdf_filename;

q=x(:,1:linkno);
dq=x(:,linkno+1:end);

ddq = FD_ABA_mex(urdf_filename, q', dq', u');
ddq=ddq';

%%

switch linkno
    case 1
        x1dot = dq(:,1); x2dot = ddq(:,1);
        out_dyn=[x1dot, x2dot];
        
    case 2
        x1dot = dq(:,1); x3dot = ddq(:,1);
        x2dot = dq(:,2); x4dot = ddq(:,2);
        out_dyn=[x1dot, x2dot, x3dot, x4dot];
        
        
    case 3       
        x1dot = dq(:,1); x4dot = ddq(:,1);
        x2dot = dq(:,2); x5dot = ddq(:,2);
        x3dot = dq(:,3); x6dot = ddq(:,3);
        out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot];
        
    case 4       
        x1dot = dq(:,1); x5dot = ddq(:,1);
        x2dot = dq(:,2); x6dot = ddq(:,2);
        x3dot = dq(:,3); x7dot = ddq(:,3);
        x4dot = dq(:,4); x8dot = ddq(:,4);
        out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot, x7dot, x8dot];
        
    case 5
        x1dot = dq(:,1); x6dot = ddq(:,1);
        x2dot = dq(:,2); x7dot = ddq(:,2);
        x3dot = dq(:,3); x8dot = ddq(:,3);
        x4dot = dq(:,4); x9dot = ddq(:,4);
        x5dot = dq(:,5); x10dot = ddq(:,5);
        
        out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot, x7dot, x8dot, x9dot, x10dot];
        

    otherwise
        
        disp('Please pick a number of links from 1 to 5');
        
end
        
phaseout.integrand = 0.5*sum(u.^2,2);
% phaseout.integrand = 0.0*u(:,1);
phaseout.dynamics = out_dyn;


