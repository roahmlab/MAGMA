function [pl,ql,pr,qr] = mypdexbc_unicycle(xl,ul,xr,ur,t,X0,Xf) 

pl = ul-X0;
ql = [0;0;0];
pr=[0;0;0];
%pr = ur-Xf;
qr = [0;0;0];
end