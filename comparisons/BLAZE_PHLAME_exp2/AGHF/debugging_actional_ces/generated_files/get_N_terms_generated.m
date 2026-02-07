function [c,f,s] = get_N_terms_generated( x,t,u,DuDx,params,X0,Xf,Xd0,Xdf)
%this function is automatically generated...
global get_EL get_G get_N_terms
N = length(u);
EL_N = get_N_terms(x,u(1),u(2),DuDx(1),DuDx(2),params(1),params(2),X0(1),X0(2),Xf(1),Xf(2),Xd0(1),Xd0(2),Xdf(1),Xdf(2));
pLx_N = EL_N(:,1);
pLxd_N = EL_N(:,2);
c = ones(N,1);
f = pLxd_N;
s = -pLx_N;
end
