function [c,f,s] = func_unicycle_GHF(x,t,u,DuDx,k)

c = [1;1;1];
f = DuDx;

s = [(DuDx(3)*(k - 1)*(DuDx(2) - DuDx(2)*cos(2*u(3)) + DuDx(1)*sin(2*u(3)) - k*DuDx(2) - k*DuDx(2)*cos(2*u(3)) + k*DuDx(1)*sin(2*u(3))))/(2*k);
 -(DuDx(3)*(k - 1)*(DuDx(1) + DuDx(1)*cos(2*u(3)) + DuDx(2)*sin(2*u(3)) - k*DuDx(1) + k*DuDx(1)*cos(2*u(3)) + k*DuDx(2)*sin(2*u(3))))/(2*k);
                             ((k - 1)*(- sin(2*u(3))*DuDx(1)^2 + 2*cos(2*u(3))*DuDx(1)*DuDx(2) + sin(2*u(3))*DuDx(2)^2))/2];

end

