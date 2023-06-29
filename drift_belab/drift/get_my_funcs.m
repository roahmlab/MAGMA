function [giveme_F,giveme_G,giveme_K]= get_my_funcs()
syms x y th t a k dx dy dth dt da real;
%h=[a*cos(th);a*sin(th);0;a;0];
h=[a^2*cos(th);a^2*sin(th);0;a^2;0];
f1=[0 0 0 0 1]';
%f2=[0 0 a 0 0]';
f2=[0 0 a 0 0]';
g1=[-sin(th);cos(th);0;0;0];
g2=[0;0;0;1;0];
bF=[h f1 f2 g1 g2];
X=[x y th t a]';
dX=[dx dy dth dt da]';

L=simplify((dX-h)'*inv(bF)'*diag([k 1 1 k k])*inv(bF)*(dX-h));
dLdX = [diff(L,X(1)) diff(L,X(2)) diff(L,X(3)) diff(L,X(4)) diff(L,X(5))]';
dLddX = [diff(L,dX(1)) diff(L,dX(2)) diff(L,dX(3)) diff(L,dX(4)) diff(L,dX(5))]';

giveme_F=matlabFunction(dLddX,'vars',[X',dX',k]);
giveme_G=matlabFunction(-dLdX,'vars',[X',dX',k]);
giveme_K=matlabFunction(inv(bF),'vars',[X',k]);

end