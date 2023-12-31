function [c,f,s] = mypdexpde_generated( x,t,u,DuDx,params,X0,Xf,Xd0,Xdf)
%this function is automatically generated...
global get_EL get_G
N = length(u);
EL = get_EL(x,u(1),u(2),DuDx(1),DuDx(2),params(1),params(2),X0(1),X0(2),Xf(1),Xf(2),Xd0(1),Xd0(2),Xdf(1),Xdf(2));
pLx = EL(:,1);
pLxd = EL(:,2);
c = ones(N,1);
f = pLxd;
s = -pLx;
end
