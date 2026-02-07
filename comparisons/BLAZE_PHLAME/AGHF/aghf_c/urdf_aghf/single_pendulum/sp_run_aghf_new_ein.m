clc; clear; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% Y0 = [0.0; zeros(n-1, 1); zeros(n, 1); zeros(m_dim, 1)];
Y0 = [-pi/2; 0.0; 0.0];
% Yf = [0.0; -pi/2; zeros(n-2, 1); zeros(n, 1); zeros(m_dim, 1)];
Yf = [0.0; 0; 0];
%% get matrices
% q = sym('q', [n, 1]);
% qd = sym('qd', [n, 1]);
% [M, C, dMdq, dCdx] = differentiate_FDcrb(model, q, qd);
%%
T = 1.0;
N = 200;
Ns = 200;
% smax = 100;
smax = 1;
lambda = 50000;

tstack = linspace(0,T,N);          
s = [0 logspace(-4, log10(smax), Ns-1)];
G = eye(2*n+m_dim, 2*n+m_dim);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

opts = odeset('AbsTol',1e-2);
m = 0;

tic
profile on
sol = pdepe(m, ...
    @(t, s, y, DyDt) s_aghf.func_pde_ein(t, s, y, DyDt, G, model, n, m_dim, B), ...
    @(t) func_ic(t, Y0, Yf, T), ...
    @(tl, xl, tr, xr, s) s_aghf.func_bc(tl, xl, tr, xr, s, Y0, Yf), ...
    tstack, s,opts);
elapsed_time = toc;
profile view
elapsed_time

%%
[q1, dq1]=pdeval(m,tstack,sol(end,:,1),tstack);
[q2, dq2]=pdeval(m,tstack,sol(end,:,2),tstack);
[u1, du1]=pdeval(m,tstack,sol(end,:,3),tstack);

y0 = Y0(1:2);
U = [u1];

% Forward simulate actual arm with ODE15s
[t,X] = ode15s(@(t,y) odefcn(t,y,1,1,U,tstack),tstack,y0,opts);
X = X';

figure
% subplot(1,2,1)
plot(q1,q2,'LineWidth',3);
hold on;
plot(X(1,:),X(2,:),'m','LineWidth',2)
legend('solution','actual trajectory')


%% make res struct
res = struct("Y0", Y0, "Yf", Yf, "T", T, "N", N, "Ns", Ns, ...
    "lambda", lambda, "smax", smax, "de_opts", opts,...
    "m", m, "n", n, "m_dim", m_dim, "tstack", tstack, "G", G,...
    "B", B, "model", model, "sol", sol, "elapsed_time", elapsed_time);


%% Extracting out inputs and forward simulating dynamics
% extract results
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = s_plot.get_result_Y(res);
% forward simulate
[t_ode, X_ode] = s_plot.get_fwd_dyn(@s_aghf.ode_func, res, Y_sol, Yd_sol);

% plotting
fig_num = 1;
idx_1 = 1;
idx_2 = 2;
s_plot.plot_ini_end_curve(res, [], idx_1, idx_2, fig_num);

fig_num = 12;
idx_1 = 2;
idx_2 = 3;
s_plot.plot_ini_end_curve(res, [], idx_1, idx_2, fig_num);

%% plotting trajectory of single state over time pde vs forward simulation
fig_num = 3;
idx_state = 1;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);

fig_num = 4;
idx_state = 2;
s_plot.plot_trajectory(Y_sol, X_ode, [], [], idx_state, fig_num, res, []);

%% visualizing deformation
figure(2)                              
hf_sol = sol;
idx_1 = 1;
idx_2 = 2;

X = hf_sol(1, :, idx_1);
Y = hf_sol(1, :, idx_2);
h3 = plot(X,Y,'k','LineWidth',2);
grid ON;
title('2D configuration space curve');
xlabel('q1');
ylabel('qd_1');
hold on;
pause;

for i=1:Ns
    X=hf_sol(i,:,idx_1);h3.XDataSource='X';
    Y=hf_sol(i,:,idx_2);h3.YDataSource='Y';
    refreshdata(h3,'caller');
    drawnow;
    pause(0.05);
end

%% initial condition
function yt_0 = func_ic(t, Y0, Yf, T)
    % straight line connecting initial point 
    % to end point
    yt_0 = Y0 + t * (Yf - Y0)/T; 

    % The following lines are hard-coded for the double pendulum
    % yt_0(1) = Y0(1) + sin(pi*(t/T));
    % yt_0(1) = Y0(1) + sin(pi*(t/T));
    yt_0(2) = Y0(2) + sin(pi*(t/T));
    % yt_0(4) = Y0(4) + sin(pi*(t/T));
end

function dydt = odefcn(t,x,mass,l,U,t_stack)

    q = x(1);
    qd = x(2);

    %getting the right u (each iteration takes about 0.14ms)
    if t == t_stack(end)
        index_stack = find(t_stack>=t);
    else
        index_stack = find(t_stack>t);
    end
    index = index_stack(1)-1;

    u = U(:,index);

    M=D_1link_Ac_ch(mass,l,q);
    C=C_1link_Ac_ch(mass,l,q,qd);
    g=G_1link_Ac_ch(mass,l,q); %gravity vector
    qdd = M\(u-C*qd-g);
    
    dydt = [qd;
            qdd];
end