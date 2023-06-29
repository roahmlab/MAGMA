function [c,f,s] = Copy_of_func_acc_inputs_GHF(x,t,u,DuDx,k)
bound=0.2;
c = [1/k;1/k;1/k;1;1];
f = DuDx;

s = [-DuDx(4)*cos(u(3))+u(4)*DuDx(3)*sin(u(3));
    -DuDx(4)*sin(u(3))-u(4)*DuDx(3)*cos(u(3));
    -DuDx(5)-u(4)*DuDx(1)*sin(u(3))+u(4)*DuDx(2)*cos(u(3));
    k*(DuDx(1)*cos(u(3))+DuDx(2)*sin(u(3))-u(4));
    k*(DuDx(3)-u(5))];


end

