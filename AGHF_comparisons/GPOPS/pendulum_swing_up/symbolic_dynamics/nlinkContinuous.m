function phaseout = nlinkContinuous(input)

x = input.phase.state;
u = input.phase.control;

m = input.auxdata.m;
l = input.auxdata.l;
linkno=input.auxdata.linkno;



% 
% st_ind=[1,3,5];
% sp_ind=[2,4,6];
% 
% m = 1;
% l = 0.1;

% x = [linspace(0,1,10)',zeros(10,1),linspace(-pi/2,0,10)',zeros(10,1),linspace(pi/2,0,10)',zeros(10,1)];
% u = [linspace(-10,10,10)',linspace(-10,10,10)',linspace(-10,10,10)'];
% m= 1
% l= 0.2
% st_ind=[1,3,5]
% sp_ind=[2,4,6]

q=x(:,1:linkno);
dq=x(:,linkno+1:end);

dqn=zeros(size(q,1),size(q,2));
ddqn=zeros(size(dq,1),size(dq,2));


switch linkno
    case 1
        for i=1:size(q,1)
    
            q_i=q(i,:)';
            dq_i=dq(i,:)';
            u_i=u(i,:)';
            M=D_1link_Ac(m,l,q_i);
            C=C_1link_Ac(m,l,q_i,dq_i);
            G=G_1link_Ac(m,l,q_i);

            ddq_i = M\(u_i-C*dq_i-G);

            dqn(i,:)=dq_i';
            ddqn(i,:)=ddq_i';
        end
        
        x1dot = dqn(:,1); x2dot = ddqn(:,1);
        out_dyn=[x1dot, x2dot];
    case 2
        for i=1:size(q,1)
    
            q_i=q(i,:)';
            dq_i=dq(i,:)';
            u_i=u(i,:)';
            M=D_2link_Ac_cm(m,l,q_i);
            C=C_2link_Ac_cm(m,l,q_i,dq_i);
            G=G_2link_Ac_cm(m,l,q_i);

            ddq_i = M\(u_i-C*dq_i-G);

            dqn(i,:)=dq_i';
            ddqn(i,:)=ddq_i';
        end
        
        x1dot = dqn(:,1); x3dot = ddqn(:,1);
        x2dot = dqn(:,2); x4dot = ddqn(:,2);
        out_dyn=[x1dot, x2dot, x3dot, x4dot];
        
        
    case 3
        
        for i=1:size(q,1)
    
            q_i=q(i,:)';
            dq_i=dq(i,:)';
            u_i=u(i,:)';
            M=D_3link_Ac(m,l,q_i);
            C=C_3link_Ac(m,l,q_i,dq_i);
            G=G_3link_Ac(m,l,q_i);

            ddq_i = M\(u_i-C*dq_i-G);

            dqn(i,:)=dq_i';
            ddqn(i,:)=ddq_i';
            
        end
        
        x1dot = dqn(:,1); x4dot = ddqn(:,1);
        x2dot = dqn(:,2); x5dot = ddqn(:,2);
        x3dot = dqn(:,3); x6dot = ddqn(:,3);
        out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot];
        
    case 4
        
        for i=1:size(q,1)
    
            q_i=q(i,:)';
            dq_i=dq(i,:)';
            u_i=u(i,:)';
            M=D_4link_Ac(m,l,q_i);
            C=C_4link_Ac(m,l,q_i,dq_i);
            G=G_4link_Ac(m,l,q_i);

            ddq_i = M\(u_i-C*dq_i-G);

            dqn(i,:)=dq_i';
            ddqn(i,:)=ddq_i';
        end
        
        x1dot = dqn(:,1); x5dot = ddqn(:,1);
        x2dot = dqn(:,2); x6dot = ddqn(:,2);
        x3dot = dqn(:,3); x7dot = ddqn(:,3);
        x4dot = dqn(:,4); x8dot = ddqn(:,4);
        out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot, x7dot, x8dot];
        
    case 5
        
        for i=1:size(q,1)
    
            q_i=q(i,:)';
            dq_i=dq(i,:)';
            u_i=u(i,:)';
            M=D_5link_Ac(m,l,q_i);
            C=C_5link_Ac(m,l,q_i,dq_i);
            G=G_5link_Ac(m,l,q_i);

            ddq_i = M\(u_i-C*dq_i-G);

            dqn(i,:)=dq_i';
            ddqn(i,:)=ddq_i';
        end
        
        x1dot = dqn(:,1); x6dot = ddqn(:,1);
        x2dot = dqn(:,2); x7dot = ddqn(:,2);
        x3dot = dqn(:,3); x8dot = ddqn(:,3);
        x4dot = dqn(:,4); x9dot = ddqn(:,4);
        x5dot = dqn(:,5); x10dot = ddqn(:,5);
        
        out_dyn=[x1dot, x2dot, x3dot, x4dot, x5dot, x6dot, x7dot, x8dot, x9dot, x10dot];
        

    otherwise
        
        disp('Please pick a number of links from 1 to 5');
        
end
        
phaseout.integrand = 0.5*sum(u.^2,2);
% phaseout.integrand = 0.0*u(:,1);
phaseout.dynamics = out_dyn;


