function [c,f,s] = func_1input_GHF(x,t,u,DuDx,k)

c = [1;1;1];
f=[k*DuDx(1);k*DuDx(2);DuDx(3)];
s=k*[sin(u(3))*DuDx(3); -cos(u(3))*DuDx(3);cos(u(3))*DuDx(2)-sin(u(3))*DuDx(1)];

end

