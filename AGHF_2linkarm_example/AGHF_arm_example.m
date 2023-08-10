%Written by: Challen Enninful Adu, May 14th 2023

%% Problem setup and solve AGHF

clear all; clc; close all;
% profile on
X0 = [pi/2 0 0 0 0 0]'; %initial value
% Xf = [0 -pi/2 0 0 0 0]'; %final value
Xf = [0 0 0 0 0 0]'; %final value
T = 1; %total time

N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 100; % max value of s
% smax = 0.1;
tstack = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 50000;
% k = 500;

%arm params
mass = 1;
l = 1;
pos_states = 2; %number of position states

%ode params and solve AGHF
opts = odeset('AbsTol',1e-2);
% opts = odeset('AbsTol',1e-2,'RelTol',1e-3);
m = 0;
tic
% profile on
sol = pdepe(m, @(t,s,x,DxDt) func_2linkarm_GHF(t,s,x,DxDt,k,mass,l,pos_states),...
    @(t) pdexic_2linkarm(t,X0,Xf,T), ...
    @(tl,xl,tr,xr,s) pdexbc_2linkarm(tl,xl,tr,xr,s,X0,Xf),...
    tstack, s, opts);
% profile viewer
toc

% profile viewer

%% Extracting out inputs and forward simulating dynamics
[q1, dq1]=pdeval(m,tstack,sol(end,:,1),tstack);
[q2, dq2]=pdeval(m,tstack,sol(end,:,2),tstack);
[q3, dq3]=pdeval(m,tstack,sol(end,:,3),tstack);
[q4, dq4]=pdeval(m,tstack,sol(end,:,4),tstack);
[u1, du1]=pdeval(m,tstack,sol(end,:,5),tstack);
[u2, du2]=pdeval(m,tstack,sol(end,:,6),tstack);

y0 = X0(1:4);
U = [u1;u2];

% Forward simulate actual arm with ODE15s
[t,X] = ode15s(@(t,y) odefcn(t,y,mass,l,U,tstack),tstack,y0,opts);
X = X';

%% Plotting x y plane
figure(3)
subplot(1,2,1)
plot(q1,q2,'LineWidth',3);
hold on;
plot(X(1,:),X(2,:),'m','LineWidth',2)
legend('solution','actual trajectory')

%%
%axis square
pbaspect([1 1 1]);
axis([min(q1)-0.2, max(q1)+0.2, min(q2)-0.2, max(q2)+0.2]);
grid ON;
xlabel('th1');
ylabel('th2');

subplot(1,2,2)
plot(q3,q4,'LineWidth',3);
hold on;
plot(X(3,:),X(4,:),'m','LineWidth',2)
legend('solution','actual trajectory')

%axis square
pbaspect([1 1 1]);
axis([min(q3)-0.2, max(q3)+0.2, min(q4)-0.2, max(q4)+0.2]);
grid ON;
xlabel('dth1');
ylabel('dth2');

%% 3d homotopy plot position states
figure                                     
hf_sol =sol;
X=hf_sol(1,:,1);
Y=hf_sol(1,:,2);
h3=plot(X,Y,'k','LineWidth',2);
grid ON;
title('2D configuration space curve');
xlabel('th1');
ylabel('th2');
hold on;
pause;

for i=1:Ns
    X=hf_sol(i,:,1);h3.XDataSource='X';
    Y=hf_sol(i,:,2);h3.YDataSource='Y';
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end

%% 3d homotopy plot velocity states
figure                                     
hf_sol =sol;
X=hf_sol(1,:,3);
Y=hf_sol(1,:,4);
h3=plot(X,Y,'k','LineWidth',2);
grid ON;
title('2D configuration space curve');
xlabel('dth1');
ylabel('dth2');
hold on;
pause;

for i=1:Ns
    X=hf_sol(i,:,3);h3.XDataSource='X';
    Y=hf_sol(i,:,4);h3.YDataSource='Y';
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end

%% ODE Equation for forward simulating dynamics

function dydt = odefcn(t,x,mass,l,U,t_stack)

    q = x(1:2);
    qd = x(3:4);

    %getting the right u (each iteration takes about 0.14ms)
    if t == t_stack(end)
        index_stack = find(t_stack>=t);
    else
        index_stack = find(t_stack>t);
    end
    index = index_stack(1)-1;

    u = U(:,index);

    M=D_2link_Ac(mass,l,q);
    C=C_2link_Ac(mass,l,q,qd);
    g=G_2link_Ac(mass,l,q); %gravity vector
    qdd = M\(u-C*qd-g);
    
    dydt = [qd;
            qdd];
end

%% PDE equation

function [c,f,a] = func_2linkarm_GHF(t,s,x,DxDt,k,m,l,pos_states) 


q = x(1:pos_states);
qd = x(pos_states+1:2*pos_states);
u = x(2*pos_states+1:end);

M=D_2link_Ac(m,l,q);
C=C_2link_Ac(m,l,q,qd);
g=G_2link_Ac(m,l,q); %gravity vector

qdd = M\(u-C*qd-g);

Fd = [qd;
      qdd;
      zeros(2,1)];

yd = DxDt;

G = diag([k k k k 1 1]); %Riemmannian Metric

%Lagrangian Derivatives
dL_dyd = G*(yd - Fd);
dL_dy = dL_dy_2link_arm(q,qd,u,yd,k,l,m);

c = [k k k k 1 1]'; %Column vector of Riemmannian Metric diagonal terms
f = dL_dyd;
a = -dL_dy;


end 
 

%% Boundary conditions

% function [pl,ql,pr,qr] = mypdexbc_1input(xl,ul,xr,ur,t,X0,Xf) %orginal
% PDEPE setup. Function below changes variables to conform to our AGHF
% formulation.
function [pl,ql,pr,qr] = pdexbc_2linkarm(tl,xl,tr,xr,s,X0,Xf) 

state_size = length(X0);

pl = xl-X0;
ql = zeros(state_size,1);
pr = xr-Xf;
qr = zeros(state_size,1);
end

%% Initial condition
function xt_0 = pdexic_2linkarm(t,X0,Xf,T,fitcoeffs)

if nargin < 5
    fitcoeffs = [];
end

xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
xt_0(3) = X0(3) + sin(pi*(t/T));
xt_0(4) = X0(4) + sin(pi*(t/T));

end




