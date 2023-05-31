function [pl,ql,pr,qr] = mypdexbc_unicycle_5_2_input(xl,ul,xr,ur,s,X0,Xf) 

pl = ul-X0;
ql = [0;0;0;0;0]; 
pr = ur-Xf;
qr = [0;0;0;0;0];
end