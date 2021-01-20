function [c,f,s] = get_N_terms_generated( x,t,u,DuDx,params,X0,Xf,Xd0,Xdf,Xmax,Umax)
%this function is automatically generated...
global get_EL get_G get_N_terms
N = length(u);
EL_N = get_N_terms(x,u(1),u(2),u(3),u(4),DuDx(1),DuDx(2),DuDx(3),DuDx(4),params(1),params(2),X0(1),X0(2),X0(3),X0(4),Xf(1),Xf(2),Xf(3),Xf(4),Xd0(1),Xd0(2),Xd0(3),Xd0(4),Xdf(1),Xdf(2),Xdf(3),Xdf(4),Xmax(1),Xmax(2),Xmax(3),Xmax(4),Umax(1),Umax(2),Umax(3),Umax(4));
pLx_N = EL_N(:,1);
pLxd_N = EL_N(:,2);
c = ones(N,1);
f = pLxd_N;
s = -pLx_N;
end
