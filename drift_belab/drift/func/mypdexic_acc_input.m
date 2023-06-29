function u0 = mypdexic_acc_input(t,X0,Xf,T)

u0=X0 + (Xf-X0)/T*t; % straight line connecting initial point to end point
u0(1)=u0(1)+0.0001*sin(pi*t/T);
end

