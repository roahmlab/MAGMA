function u0 = mypdexic_generated(x, X)
%this function is automatically generated...
X0 = X(:,1);
Xf = X(:,end);
N = length(X(1,:));
n = length(X(:,1));
u0 = zeros(n,1);
T=1;
u0 = [X0(1)*cos(pi*x/T);(-pi^2*sin(pi*x/T))/(2*T)];
