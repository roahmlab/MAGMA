function sol=random_trial(t,s,X0,Xf,k)
%X0 = [0 0 0]'; %initial value
%Xf = [0 1 pi]'; %final value
% N = 500; % grids of x vs t (time)
% Ns = 200; % grids of x vs s (evolution of curve)
% smax = 10 ; % max value of s
% t = linspace(0,1,N);          
% s = [0 logspace(-4,log10(smax),Ns-1)];
%k = 1000;

Tguess=5;

%snr=10;
global giveme_F giveme_G
[giveme_F,giveme_G,giveme_K]=get_my_funcs;

opts = odeset('AbsTol',1e-4);
m = 0;
sol = pdepe(m,@(x,t,u,DuDx) mypde(x,t,u,DuDx,k),@(x) mypdeic(x,X0,Xf,Tguess),@(xl,ul,xr,ur,t) mypdebc(xl,ul,xr,ur,t,X0,Xf),t,s,opts);


end

function [c,f,s]=mypde(t,s,x,DxDt,k)
global giveme_F giveme_G

c =[1;1;1;1;1];
f=giveme_F(x(1),x(2),x(3),x(4),x(5),DxDt(1),DxDt(2),DxDt(3),DxDt(4),DxDt(5),k);
s=giveme_G(x(1),x(2),x(3),x(4),x(5),DxDt(1),DxDt(2),DxDt(3),DxDt(4),DxDt(5),k);

end

function [pl,ql,pr,qr]=mypdebc(xl,ul,xr,ur,t,X0,Xf)
pl=[ul(1)-X0(1);
    ul(2)-X0(2);
    ul(3)-X0(3);
    ul(4);
    0];
ql=[0;0;0;0;1];
pr=[ur(1)-Xf(1);
    ur(2)-Xf(2);
    ur(3)-Xf(3);
    0;
    0];
qr=[0;0;0;1;1];
end

function u0=mypdeic(t,X0,Xf,Tguess)
u0=[X0;0;1]+[Xf-X0;Tguess;0]*t;
end
