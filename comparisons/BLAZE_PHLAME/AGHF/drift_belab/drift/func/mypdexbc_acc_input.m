function [pl,ql,pr,qr] = mypdexbc_acc_input(xl,ul,xr,ur,t,X0,Xf) 

pl = ul-X0;
ql = [0;0;0;0;0];
pr = ur-Xf;
qr = [0;0;0;0;0];
end