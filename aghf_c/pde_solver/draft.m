clear; clc; close all;

% parameters shared with the ODE routine
global ncall ndss

% initial condition
n = 21; % for discretizing space
u0 = zeros(n, 1);
% this implicitly assumes equidistant grid points
for ii = 1 : n
    u0(ii) = sin( (pi / 2.0) * (ii - 1) / (n - 1));
end

% independent variable for ODE integration
t0 = 0.0;
tf = 2.5;
tout = linspace(t0, tf, n); % n also for discretizing time
nout = n;
ncall = 0;

% ODE integration
mf = 1; % chooses which ode to solve
reltol = 1.0e-4;
abstol = 1e-4;
options = odeset('RelTol', reltol, 'AbsTol', abstol);
if (mf == 1) % explicit FD, forward euler
    [t, u] = ode15s(@pde_1, tout, u0, options);
end
% elseif (mf == 2)
%     ndss = 4; % ndss = 2, 4, 6, 8 or 10 required
%     [t, u] = ode15s(@pde_2, t_out, u0, options);
% elseif (mf == 3)
%     ndss = 44; % ndss = 42, 44, 46, 48, 50
%     [t, u] = ode15s(@pde_3, tout, u0, options);
% end

% Store numerical and analytical solutions, errors at x = 1/2
n2=(n-1)/2.0+1;
sine=sin(pi/2.0*0.5);
for i=1:nout
  u_plot(i)=u(i,n2);
  u_anal(i)=exp(-pi^2/4.0*t(i))*sine;
  err_plot(i)=u_plot(i)-u_anal(i);
end

% Display selected output
fprintf('\n mf = %2d   abstol = %8.1e   reltol = %8.1e\n',...
        mf,abstol,reltol);
fprintf('\n     t       u(0.5,t)  u_anal(0.5,t)   err u(0.5,t)\n');
for i=1:5:nout
  fprintf('%6.3f%15.6f%15.6f%15.7f\n',...
          t(i),u_plot(i),u_anal(i),err_plot(i));
end
fprintf('\n ncall = %4d\n',ncall);



