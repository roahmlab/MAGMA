%% Initialization
X0 = [0 0 0]'; %initial value
Xf = [0 1 0]'; %final value
N = 500; % grids of x vs t (time)
Ns = 200; % grids of x vs s (evolution of curve)
smax = 10 ; % max value of s
t = linspace(0,1,N);          
s = [0 logspace(-4,log10(smax),Ns-1)];
k = 1000;


%% 3d homotopy plot
X=sol(1,:,1);
Y=sol(1,:,2);
Z=sol(1,:,3);
title('3D configuration space curve');

h3=plot3(X,Y,Z,'k','LineWidth',2);
axis([-1,1,-0.5,1.5,0,3]);
grid ON;
xlabel('x');
ylabel('y');
zlabel('\theta');
pbaspect([1 1 1]);
view(-45,30)
hold on;
pause;

for i=1:Ns
    X=sol(i,:,1);h3.XDataSource='X';
    Y=sol(i,:,2);h3.YDataSource='Y';
    Z=sol(i,:,3);h3.ZDataSource='Z';
    
    refreshdata(h3,'caller');
    drawnow;
    %pause(0.05);
end

%% control extraction and time rescale
[giveme_F,giveme_G,giveme_K]=get_my_funcs;

[x, dx]=pdeval(0,t,sol(end,:,1),t);
[y, dy]=pdeval(0,t,sol(end,:,2),t);
[th, dth]=pdeval(0,t,sol(end,:,3),t);
[tau,dtau]=pdeval(0,t,sol(end,:,4),t);
[a,da]=pdeval(0,t,sol(end,:,5),t);

X=zeros(5,N);
Y=zeros(3,N);
u=zeros(5,N);
%X(:,1)=X0;
X(:,1)=[x(1);y(1);th(1);tau(1);a(1)];
Y(:,1)=X0;
for i=1:N
    u(:,i)=giveme_K(x(i),y(i),th(i),tau(i),a(i),k)*[dx(i),dy(i),dth(i),dtau(i),da(i)]';
    if i<N
        X(:,i+1)=X(:,i)+(X(5,i)^2*[cos(X(3,i)),sin(X(3,i)),0,1,0]'+[0 0 0 0 1]'*u(2,i)+[0 0 X(5,i) 0 0]'*u(3,i))*1/N;
    end
end

true_tau=X(4,:);
%plot(t,X(4,:),t,tau);%control in real time;
true_u=u(3,:)./X(5,i);

for i=1:N-1
    Y(:,i+1)=Y(:,i)+( [cos(Y(3,i)) sin(Y(3,i)) 0]'+ [0 0 1]'*true_u(i))*(true_tau(i+1)-true_tau(i));
end

figure;
plot3(Y(1,:),Y(2,:),Y(3,:));
axis equal;
hold on;
%plot3(X(1,:),X(2,:),X(3,:));
plot3(x,y,th);



%% Compute cost
cost=0;
true_u=u(3,:)./X(5,i);
for i=1:N-1
cost=cost+true_u(i)^2*(true_tau(i+1)-true_tau(i));
end
cost



