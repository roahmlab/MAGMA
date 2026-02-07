% based on challen's code
function pendulum_dynamics_gen(linkno, g, mass_pos, folder_store)
    % dynamics: D(q)qdd + C(q, qd)qd + G(q) = Bu + J*l
    % here we only compute D, C and G
    % Input:
    % =====
    % linkno: integer : number of links
    % g: gravity constant : m/s^2
    % mass_pos: float : indicate the fraction of the position of the mass on the link
    %       mass_pos=1 indicates that the mass is at the end, =0.5 at the middle.
    % folder_store: str: name of folder where the functions will be stored
    % NOTE: Works at most with 5 links
    
    % Define Symbolic Terms
    syms l m
    syms th1 th2 th3 th4 th5
    % syms dth1 dth2 dth3
    q= sym('th',[linkno,1],'real');
    dq=sym('dth',[linkno,1],'real');
    
    % Define Position Vectors
    % g=9.81;
    r=l*mass_pos; 
    
    pbase = [0; 0];
    p1_m = pbase + [r*cos(th1); r*sin(th1)];
    p1= pbase + [l*cos(th1); l*sin(th1)];
    p2_m = p1 + [r*cos(th1+th2); r*sin(th1+th2)];
    p2 = p1 + [l*cos(th1+th2); l*sin(th1+th2)];
    p3_m = p2 + [r*cos(th1+th2+th3); r*sin(th1+th2+th3)];
    p3= p2 + [l*cos(th1+th2+th3); l*sin(th1+th2+th3)];
    p4_m = p3 + [r*cos(th1+th2+th3+th4); r*sin(th1+th2+th3+th4)];
    p4= p3 + [l*cos(th1+th2+th3+th4); l*sin(th1+th2+th3+th4)];
    p5_m = p4 + [r*cos(th1+th2+th3+th4+th5); r*sin(th1+th2+th3+th4+th5)];
    p5= p4 + [l*cos(th1+th2+th3+th4+th5); l*sin(th1+th2+th3+th4+th5)];
    
    % Define Velocity Vectors
    % Note that I implement the chain rule here. 
    %(d/dt)f(q) = (partial(f)/partial(q))*dq = jacobian(f,q)*dq
    
    v_p1 = jacobian(p1_m,q)*dq;
    v_p2 = jacobian(p2_m,q)*dq;
    v_p3 = jacobian(p3_m,q)*dq;
    v_p4 = jacobian(p4_m,q)*dq;
    v_p5 = jacobian(p5_m,q)*dq;
    
    % Define Kinetic Energy
    % Note that [x y] * [x ; y] = x^2 + y^2
    
    KE_p1 = simplify((1/2)*m*v_p1.'*v_p1);
    KE_p2 = simplify((1/2)*m*v_p2.'*v_p2);
    KE_p3 = simplify((1/2)*m*v_p3.'*v_p3);
    KE_p4 = simplify((1/2)*m*v_p4.'*v_p4);
    KE_p5 = simplify((1/2)*m*v_p5.'*v_p5);
    
    switch linkno
        case 1
            KE = KE_p1;
        case 2
            KE = KE_p1 + KE_p2;
        case 3
            KE = KE_p1 + KE_p2 + KE_p3;
        case 4
            KE = KE_p1 + KE_p2 + KE_p3 + KE_p4;
        case 5
            KE = KE_p1 + KE_p2 + KE_p3 + KE_p4 + KE_p5;
        otherwise
            message='Invalid link number selected. Must be between 1 and 5 links';
            error(message);
    end    
    
    KE=simplify(KE);
    
    % Define Potential Energy
    switch linkno
        case 1
            PE = m*g*p1_m(2);
        case 2
            PE = m*g*p1_m(2) + m*g*p2_m(2);
        case 3
            PE = m*g*p1_m(2) + m*g*p2_m(2) + m*g*p3_m(2);
        case 4
            PE = m*g*p1_m(2) + m*g*p2_m(2) + m*g*p3_m(2) + m*g*p4_m(2);
        case 5
            PE = m*g*p1_m(2) + m*g*p2_m(2) + m*g*p3_m(2) + m*g*p4_m(2) + m*g*p5_m(2);
        otherwise
            message='Invalid link number selected. Must be between 1 and 5 links';
            error(message);
    end
    
    PE = simplify(PE);
    
    % Define Equations of Motion
    % Model NOTATION: Spong and Vidyasagar, page 142, Eq. (6.3.12)
    %                 D(q)ddq + C(q,dq)*dq + G(q) = B*tau
    
    L=KE-PE;
    
    % % Showing the derivation of torso component of the D matrix
    % D_torso = jacobian(p_torso,q).'*jacobian(p_torso,q)*M_T
    % KE_torso2 = (1/2)*dq.'*D_torso*dq % compare to KE_torso, it is the same!
    
    
    G=jacobian(PE,q).';
    G=simplify(G);
    D=simplify(jacobian(KE,dq).');
    D=simplify(jacobian(D,dq));
    
    syms C real
    n=max(size(q));
    for k=1:n
        for j=1:n
            C(k,j)=0*g;
            for i=1:n
                C(k,j)=C(k,j)+(1/2)*(diff(D(k,j),q(i))+diff(D(k,i),q(j))-diff(D(i,j),q(k)))*dq(i);
            end
        end
    end
    C=simplify(C);
    
    % Make matlab functions for the D,C and G matrices
    switch linkno
        case 1
            matlabFunction(D,'File', string(folder_store) + '/D_1link_Ac_sg','Vars',{m,l,q});
            matlabFunction(C,'File', string(folder_store) + '/C_1link_Ac_sg','Vars',{m,l,q,dq});
            matlabFunction(G,'File', string(folder_store) + '/G_1link_Ac_sg','Vars',{m,l,q});
        case 2
            matlabFunction(D,'File', string(folder_store) + '/D_2link_Ac_sg','Vars',{m,l,q});
            matlabFunction(C,'File', string(folder_store) + '/C_2link_Ac_sg','Vars',{m,l,q,dq});
            matlabFunction(G,'File', string(folder_store) + '/G_2link_Ac_sg','Vars',{m,l,q});
        case 3
            matlabFunction(D,'File', string(folder_store) + '/D_3link_Ac_sg','Vars',{m,l,q});
            matlabFunction(C,'File', string(folder_store) + '/C_3link_Ac_sg','Vars',{m,l,q,dq});
            matlabFunction(G,'File', string(folder_store) + '/G_3link_Ac_sg','Vars',{m,l,q});
        case 4
            matlabFunction(D,'File', string(folder_store) + '/D_4link_Ac_sg','Vars',{m,l,q});
            matlabFunction(C,'File', string(folder_store) + '/C_4link_Ac_sg','Vars',{m,l,q,dq});
            matlabFunction(G,'File', string(folder_store) + '/G_4link_Ac_sg','Vars',{m,l,q});
        case 5
            matlabFunction(D,'File', string(folder_store) + '/D_5link_Ac_sg','Vars',{m,l,q});
            matlabFunction(C,'File', string(folder_store) + '/C_5link_Ac_sg','Vars',{m,l,q,dq});
            matlabFunction(G,'File', string(folder_store) + '/G_5link_Ac_sg','Vars',{m,l,q});
        otherwise
            message='Invalid link number selected. Must be between 1 and 5 links';
            error(message);
    end
    
    end