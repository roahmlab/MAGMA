clear; clc; close all;
% profile on
X0 = [-pi/2; 0.0; 0.0];
Xf = [0.0; 0; 0];
T = 2; %total time

N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 100; % max value of s
% smax = 0.05;
tstack = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 50000;

%arm params
mass = 1;
l = 1;
pos_states = 1; %number of position states

%ode params and solve AGHF
opts = odeset('AbsTol',1e-4);
% opts = odeset('AbsTol',1e-2,'RelTol',1e-3);
m = 0;
tic
sol = pdepe(m,...
    @(t,s,x,DxDt) func_2linkarm_GHF(t,s,x,DxDt,k,mass,l,pos_states),...
    @(t) pdexic_2linkarm(t,X0,Xf,T),...
    @(tl,xl,tr,xr,s) pdexbc_2linkarm(tl,xl,tr,xr,s,X0,Xf),...
    tstack,s,opts);
toc

%%
[q1, dq1]=pdeval(m,tstack,sol(end,:,1),tstack);
[q2, dq2]=pdeval(m,tstack,sol(end,:,2),tstack);
[u1, du1]=pdeval(m,tstack,sol(end,:,3),tstack);

y0 = X0(1:2);
U = [u1];

% Forward simulate actual arm with ODE15s
[t,X] = ode15s(@(t,y) odefcn(t,y,mass,l,U,tstack),tstack,y0,opts);
X = X';

%% Plotting x y plane
figure
% subplot(1,2,1)
plot(q1,q2,'LineWidth',3);
hold on;
plot(X(1,:),X(2,:),'m','LineWidth',2)
legend('solution','actual trajectory')

%axis square
% pbaspect([1 1 1]);
% axis([min(q1)-0.2, max(q1)+0.2, min(q2)-0.2, max(q2)+0.2]);
% grid ON;
% xlabel('th1');
% ylabel('th2');
% 
% subplot(1,2,2)
% plot(q,q4,'LineWidth',3);
% hold on;
% plot(X(3,:),X(4,:),'m','LineWidth',2)
% legend('solution','actual trajectory')
% 
% %axis square
% pbaspect([1 1 1]);
% axis([min(q3)-0.2, max(q3)+0.2, min(q4)-0.2, max(q4)+0.2]);
% grid ON;
% xlabel('dth1');
% ylabel('dth2');


%% functions


function dydt = odefcn(t,x,mass,l,U,t_stack)

    q = x(1);
    qd = x(2);

    %getting the right u (each iteration takes about 0.14ms)
    if t == t_stack(end)
        index_stack = find(t_stack>=t);
    else
        index_stack = find(t_stack>t);
    end
    index = index_stack(1)-1;

    u = U(:,index);

    M=D_1link_Ac_ch(mass,l,q);
    C=C_1link_Ac_ch(mass,l,q,qd);
    g=G_1link_Ac_ch(mass,l,q); %gravity vector
    qdd = M\(u-C*qd-g);
    
    dydt = [qd;
            qdd];
end

function [c,f,a] = func_2linkarm_GHF(t,s,x,DxDt,k,m,l,pos_states) 


q = x(1:pos_states);
qd = x(pos_states+1:2*pos_states);
u = x(2*pos_states+1:end);

M=D_1link_Ac_ch(m,l,q);
C=C_1link_Ac_ch(m,l,q,qd);
g=G_1link_Ac_ch(m,l,q); %gravity vector

qdd = M\(u-C*qd-g);

Fd = [qd;
      qdd;
      zeros(1,1)];

yd = DxDt;

G = diag([k k 1]); %Riemmannian Metric

%Lagrangian Derivatives
dL_dyd = G*(yd - Fd);
dL_dy = dL_dy_1link_arm(q,qd,u,yd,k,l,m);

c = [k k 1]'; %Column vector of Riemmannian Metric diagonal terms
f = dL_dyd;
a = -dL_dy;

end 

function [pl,ql,pr,qr] = pdexbc_2linkarm(tl,xl,tr,xr,s,X0,Xf) 

state_size = length(X0);

pl = xl-X0;
ql = zeros(state_size,1);
pr = xr-Xf;
qr = zeros(state_size,1);
end

function xt_0 = pdexic_2linkarm(t,X0,Xf,T,fitcoeffs)

if nargin < 5
    fitcoeffs = [];
end

xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
% xt_0(2) = X0(2) + sin(pi*(t/T));
% xt_0(4) = X0(4) + sin(pi*(t/T));

end