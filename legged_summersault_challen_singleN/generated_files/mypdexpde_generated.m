function [c,f,s] = mypdexpde_generated( x,t,u,DuDx,DuDxx,params)
%this function is automatically generated...
global get_EL get_G
N = length(u);
EL = get_EL(x,u(1),DuDx(1),DuDxx(1),params(1),params(2));
pLx = EL(:,1);
pLxd = EL(:,2);
c = ones(N,1);
f = pLxd;
s = -pLx;
end
