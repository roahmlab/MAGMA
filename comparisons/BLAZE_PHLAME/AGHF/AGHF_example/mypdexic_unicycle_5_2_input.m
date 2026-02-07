function u0 = mypdexic_unicycle_5_2_input(t,X0,Xf,T)

u0=X0 + (Xf-X0)/T*t; % straight line connecting initial point to end 
u0(1)=0.5*sin(2*pi*t/T); %sine wave for the qx state

end

