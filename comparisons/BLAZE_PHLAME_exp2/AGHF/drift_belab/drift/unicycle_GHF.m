%% GHF
%clear;clc;
addpath('func');

X0 = [0 0 0]'; %initial value
Xf = [0 2 0]'; %final value
T = 1; %total time
N = 500; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 4 ; % max value of s
t = linspace(0,T,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 100;

snr=10;

opts = odeset('AbsTol',1e-4);
m = 0;
sol = pdepe(m,@(x,t,u,DuDx) func_unicycle_GHF(x,t,u,DuDx,k),@(x) mypdexic_unicycle(x,X0,Xf,T),@(xl,ul,xr,ur,t) mypdexbc_unicycle(xl,ul,xr,ur,t,X0,Xf),t,s,opts);

%%
[x, dx]=pdeval(m,t,sol(end,:,1),t);
[y, dy]=pdeval(m,t,sol(end,:,2),t);
[th, dth]=pdeval(m,t,sol(end,:,3),t);

% extract control and integrate dynamics

    u1=cos(th).*dx+sin(th).*dy;
    u2=dth;
    
    n_u1=awgn(u1,snr);
    n_u2=awgn(u2,snr);

X = zeros(3,N);
X(:,1) = X0;

for i =1: (N-1)
    X(:,i+1) = X(:,i) + ( [cos(X(3,i)) sin(X(3,i)) 0].'*n_u1(i)+ [0 0 1]'*n_u2(i) )*T/N; % dynamics
end


%% plot x y plane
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
%% 3d homotopy plot
figure                                     

X=sol(1,:,1);
Y=sol(1,:,2);
Z=sol(1,:,3);
h3=plot3(X,Y,Z,'k','LineWidth',2);
axis([-2,2,-2,2,-5,5]);
grid ON;
title('3D configuration space curve');
xlabel('x');
ylabel('y');
zlabel('\theta');
hold on;
pause;

for i=1:Ns
    X=sol(i,:,1);h3.XDataSource='X';
    Y=sol(i,:,2);h3.YDataSource='Y';
    Z=sol(i,:,3);h3.ZDataSource='Z';
    
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end




%% convergence and cost
% figure 
% plot(s, sol(:,floor(N/10),1));
% title('convegence of x(t) at selected t')
% hold on
% plot(s, sol(:,floor(N/3),1));
% plot(s, sol(:,floor(2*N/3),1));
% plot(s, sol(:,floor(9*N/10),1));


cost_u = zeros(1,Ns);
cost_v = zeros(1,Ns);
for kk = 1:Ns
    [x_temp, dx_temp]=pdeval(m,t,sol(kk,:,1),t);
    [y_temp, dy_temp]=pdeval(m,t,sol(kk,:,2),t);
    [th_temp, dth_temp]=pdeval(m,t,sol(kk,:,3),t);
    for i = 1:N
        %v(i) = norm([dx(i) dy(i)]);
        u1=dx_temp(i)*cos(th_temp(i))+dy_temp(i)*sin(th_temp(i));
        u2=dth_temp(i);
        u3=dx_temp(i)*-sin(th_temp(i))+dy_temp(i)*cos(th_temp(i));
        cost_u(kk) = cost_u(kk) + (u1^2+u2^2)*(T/(N-1));
        cost_v(kk) =cost_v(kk)+u3^2*(T/(N-1));
        
    end
end

figure
plot(s,cost_u);
title('cost vs s')
hold on;
plot(s,cost_v,'r');
plot(s,cost_u+k*cost_v,'m');
legend('u^2','v^2','u^2+k*v^2');


