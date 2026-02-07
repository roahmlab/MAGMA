%Written by: Challen Enninful Adu
%Date: 05/14/2023

%% Get the arm dynamics

% m = 1;
% l = 0.1;
% addpath('N_link_Acrobot/')
symbolic = 1; %specify is you want symbolic derivation or not'
save_jac = 1; %make a new matlab function

if symbolic
%     M = sym('M',[2,2],'real');
%     C = sym('C',[2,2],'real');
%     g = sym('g',[2,1],'real');
    u = sym('u',[1,1],'real');
    yd = sym('yd',[3,1],'real');
    q = sym('q',[1,1],'real');
    qd = sym('qd',[1,1],'real');
    syms k m l real
    
    M=D_1link_Ac(m,l,q);
    C=C_1link_Ac(m,l,q,qd);
    g=G_1link_Ac(m,l,q); %gravity vector
else
    M=D_1link_Ac(m,l,q_i);
    C=C_1link_Ac(m,l,q_i,dq_i);
    g=G_1link_Ac(m,l,q_i); %gravity vector
end

qdd = M\(u-C*qd-g);



%%

Fc = eye(2);

G = diag([k k 1]); %Riemmannian Metric

Fd = [qd;
      qdd;
      zeros(1,1)];

F_bar = eye(6);

L = (yd - Fd)'*G*(yd - Fd);

dL_dyd = G*(yd - Fd);

dL_dy = simplify(jacobian(L,[q;qd;u])');

if save_jac
    matlabFunction(dL_dy,'File','dL_dy_1link_arm','Vars',{q,qd,u,yd,k,l,m});
    dL_dy2 = dL_dy_1link_arm(q,qd,u,yd,k,l,m);
    simplify(dL_dy2-dL_dy)
end


%%

% dL_dy = 
 






