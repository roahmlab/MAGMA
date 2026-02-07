% An implementation of example 5.2 from the following AGHF paper:
%"The Affine Geometric Heat Flow and Motion Planning for Dynamic Systems"
%Liu, Bellabas et al
%https://arxiv.org/pdf/1905.02321.pdf

%Written by: Challen Enninful Adu, May 7th 2023

%% Set up initial and final conditions, parameters T, smax and k (lambda from the paper) and solve AGHF

X0 = [0 0 0 0 0]'; %initial value
Xf = [0 -1 0 0 0]'; %final value
T = 1; %total time
N = 200; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 1000; % max value of s
t = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 50000;


opts = odeset('AbsTol',1e-4);
m = 0;

%solve the PDE with matlab's PDEPE
tic
sol = pdepe(m,@(t,s,x,DxDt) pdefunc_unicycle_5_2_GHF(t,s,x,DxDt,k),@(t) mypdexic_unicycle_5_2_input(t,X0,Xf,T),@(xl,ul,xr,ur,s) mypdexbc_unicycle_5_2_input(xl,ul,xr,ur,s,X0,Xf),t,s,opts);
toc
%% Extract out PDE solutions

[x, dx]=pdeval(m,t,sol(end,:,1),t);
[y, dy]=pdeval(m,t,sol(end,:,2),t);
[th, dth]=pdeval(m,t,sol(end,:,3),t);
[u1,du1]=pdeval(m,t,sol(end,:,4),t);
[u2,du2]=pdeval(m,t,sol(end,:,5),t);

% extract controls and euler integrate dynamics
X = zeros(5,N);
X(:,1) = X0;
for i =1: (N-1)
    X(:,i+1) = X(:,i) + ([X(4,i)*cos(X(3,i)) X(4,i)*sin(X(3,i)) X(5,i) du1(i) du2(i)].') *(t(i+1)-t(i)); % dynamics
end


%% plot final AGHF x-y trajectory in the x-y plane
figure
plot(x,y,'LineWidth',3);
hold on;
plot(X(1,:),X(2,:),'m','LineWidth',2)
legend('solution','actual trajectory')
scale = 0.2;

X1=[cos(th); sin(th)];
X2=[-sin(th); cos(th)];
X11=[cos(X(3,:)); sin(X(3,:))];
X22=[-sin(X(3,:)); cos(X(3,:))];
Xplot1 = [x(1) x(1)+scale*X1(1,1)];
Yplot1 = [y(1) y(1)+scale*X1(2,1)];
Xplot2 = [x(1) x(1)+scale*X2(1,1)];
Yplot2 = [y(1) y(1)+scale*X2(2,1)];
Xplot11 = [X(1,1) X(1,1)+scale*X11(1,1)];
Yplot11 = [X(2,1) X(2,1)+scale*X11(2,1)];
Xplot22 = [X(1,1) X(1,1)+scale*X22(1,1)];
Yplot22 = [X(2,1) X(2,1)+scale*X22(2,1)];

h1=plot(Xplot1, Yplot1,'r','LineWidth',3);
hold on;
h2=plot(Xplot2, Yplot2,'g','LineWidth',3);
hold on;
h11=plot(Xplot11, Yplot11,'--r','LineWidth',2);
hold on;
h22=plot(Xplot22, Yplot22,'--g','LineWidth',2);
hold on;
%axis square
pbaspect([1 1 1]);
axis([min(x)-0.2, max(x)+0.2, min(y)-0.2, max(y)+0.2]);
grid ON;
xlabel('x');
ylabel('y');
pause;

%Animate unicyle following the trajectory
for i=1:N
    Xplot1=[x(i) x(i)+scale*X1(1,i)];h1.XDataSource='Xplot1';
    Yplot1=[y(i) y(i)+scale*X1(2,i)];h1.YDataSource='Yplot1';
    Xplot2=[x(i) x(i)+scale*X2(1,i)];h2.XDataSource='Xplot2';
    Yplot2=[y(i) y(i)+scale*X2(2,i)];h2.YDataSource='Yplot2';
    Xplot11=[X(1,i) X(1,i)+scale*X11(1,i)];h11.XDataSource='Xplot11';
    Yplot11=[X(2,i) X(2,i)+scale*X11(2,i)];h11.YDataSource='Yplot11';
    Xplot22=[X(1,i) X(1,i)+scale*X22(1,i)];h22.XDataSource='Xplot22';
    Yplot22=[X(2,i) X(2,i)+scale*X22(2,i)];h22.YDataSource='Yplot22';
    
    refreshdata(h1,'caller');
    refreshdata(h2,'caller');
    refreshdata(h11,'caller');
    refreshdata(h22,'caller');
    drawnow;
    pause(0.02)
end
%% 3d homotopy deformation plot
figure                                     
hf_sol =sol;
X=hf_sol(1,:,1);
Y=hf_sol(1,:,2);
Z=hf_sol(1,:,3);
h3=plot3(X,Y,Z,'k','LineWidth',2);
%axis([-1,1,-1,1,-1,1]);
grid ON;
title('3D configuration space curve');
xlabel('x');
ylabel('y');
zlabel('\theta');
hold on;
pause;

for i=1:Ns
    X=hf_sol(i,:,1);h3.XDataSource='X';
    Y=hf_sol(i,:,2);h3.YDataSource='Y';
    Z=hf_sol(i,:,3);h3.ZDataSource='Z';
    
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end


