function phaseout = kinovaContinuous_pino(input)

x = input.phase.state;
u = input.phase.control;

linkno=input.auxdata.linkno;
urdf_filename = input.auxdata.urdf_filename;

q=x(:,1:linkno);
dq=x(:,linkno+1:end);

% if size(q',1) ~= 7 || size(dq',1) ~= 7 || size(u',1) ~= 7
%     q;
% end

ddq = FD_ABA_mex(urdf_filename, q', dq', u');
ddq=ddq';

%%


x1dot = dq(:,1); x8dot = ddq(:,1);
x2dot = dq(:,2); x9dot = ddq(:,2);
x3dot = dq(:,3); x10dot = ddq(:,3);
x4dot = dq(:,4); x11dot = ddq(:,4);
x5dot = dq(:,5); x12dot = ddq(:,5);
x6dot = dq(:,6); x13dot = ddq(:,6);
x7dot = dq(:,7); x14dot = ddq(:,7);
        
out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot, x7dot, x8dot, x9dot, x10dot, x11dot, x12dot, x13dot, x14dot];
        
        
phaseout.integrand = 0.5*sum(u.^2,2);
% phaseout.integrand = 0.0*u(:,1);
phaseout.dynamics = out_dyn;


