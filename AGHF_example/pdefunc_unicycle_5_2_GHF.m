function [c,f,a] = pdefunc_unicycle_5_2_GHF(t,s,x,DxDt,k)

dqx = DxDt(1);
dqy = DxDt(2);
dth = DxDt(3);
du1 = DxDt(4);
du2 = DxDt(5);

qx = x(1);
qy = x(2);
th = x(3);
u1 = x(4);
u2 = x(5);

c = [k;k;k;1;1]; %make this a column vector of the diagonal terms of G

%dL/d_xd
f = [k*(dqx - u1*cos(th));
    k*(dqy - u1*sin(th));
            k*(dth - u2);
                     du1;
                     du2]; 

% -dL/dx
a = -[0;
     0;
    k*u1*sin(th)*(dqx - u1*cos(th)) - k*u1*cos(th)*(dqy - u1*sin(th));
    - k*cos(th)*(dqx - u1*cos(th)) - k*sin(th)*(dqy - u1*sin(th));
    -(k*(2*dth - 2*u2))/2];


end

