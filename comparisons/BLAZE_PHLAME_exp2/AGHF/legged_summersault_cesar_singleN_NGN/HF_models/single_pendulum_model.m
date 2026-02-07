% 2-link pendulum, mostly copied from `diver_midair_model.m` and then modified with the 
% dynamics of the 2 -link pendulum
function [get_f, get_F, get_H, get_L, N, M] = single_pendulum_model(flags, params,  param_model, extra_params)
    global get_EL get_G get_N_terms get_F
    persistent get_EL1 get_G1 get_f1 get_F1 get_H1 get_L1 N1 M1
    if( isempty(get_G1) )
        
        %-------------------this portion should be edited------------------%
        
        m = param_model(1); 
        l = param_model(2); 
        g = param_model(3);
        
        % symbolic states
        N = 2; % # of states
        M = 1; % # of inputs
        X = sym('X', [N 1],'real');
        Xd = sym('Xd', [N 1],'real');
        X0 = sym('X0', [N 1],'real');
        Xf = sym('Xf', [N,1], 'real');
        Xd0 = sym('Xd0', [N 1],'real');
        Xdf = sym('Xdf', [N,1], 'real');
        k = params(1);
        alpha = params(2);
        
        in = [];
        if (flags(1))
            syms k real;
            in = [in; k];
        end
        
        if (flags(2))
            syms alpha real;
            in = [in; alpha];
        end
        
        % HF formulation
        th1=X(1);
        th1d=X(2);  
        
        %q = [x y th th1 th2].';
        % qd = [thd th1d th2d].';
        q = [th1];
        qd = [th1d];
        
        D_dynamics = D_1link_Ac_sg(m, l, q);
        C_dynamics = C_1link_Ac_sg(m, l, q, qd);
        G_dynamics = G_1link_Ac_sg(m, l, q);
      
        Dinv = (D_dynamics^(-1));
        
        f = [qd; -Dinv*(C_dynamics*qd + G_dynamics)];
        F = [eye(N/2) zeros(N/2, N/2); zeros(N/2, N/2) Dinv];
        F_inv = [eye(N/2) zeros(N/2, N/2); zeros(N/2, N/2) D_dynamics];
        
    
        
        %kb = 0.0001; % barrier function gain
        %pb = 1; % order of barrier function
        %b = kb/(th2-pi/2)^pb + kb/(th2+pi/2)^pb;
        
        % K = diag([k k k k 1 1]);
        K = diag([k * ones(N-M, 1); ones(M, 1)] );

        %H = simplify( (F.')^(-1)*K*F^(-1) );
        H = F_inv*K*F_inv; % since D is symmetric
        %G = (b+1)*H;
        G = H;
        %L =  (Xd - f).' * G * (Xd - f) ;
        k_step = 50;
        step = @(tt,tt1) 1/(1+exp(-2*k_step*(tt-tt1)));
        
        th2_max = 1.9;
        b = 0;
        %b = 10*( k*(th2-th2_max)^2*step(th2,th2_max) + k*(th2+th2_max)^2*(1-step(th2,-th2_max)) );
        
        %b = 10*k*(th+th1)^2;
        %b = 0;
        %L =  (Xd - f*alpha).' * G * (Xd - f*alpha);
        L =  (Xd - f*alpha).' * G * (Xd - f*alpha) + b;
        
        
        
        %---------------------------------------------------------------------%
        
        %---------the following part are generic, don't need to edit----------%
        
        syms tt real
        
        pLx = sym('pLx', [N 1],'real');
        pLxd = sym('pLxd', [N 1],'real');
        for i=1:N
            pLx(i) =  diff(L,X(i));
            pLxd(i) = diff(L,Xd(i));
        end
        
        % pdepe S experiment to enforce M(.) 
        % pLx(1) = -pLxd(2);
        % pLxd(1) = 0;
        % pLx(2) = 0;
        % 
        % temp = subs(pLxd(2),X,X0);
        % temp = subs(temp,Xd,Xd0);
        % temp2 = subs(pLxd(2),X,Xf);
        % temp2 = subs(temp2,Xd,Xdf);

        % pLx(1) = -(temp2(1)-temp(1));
        % pLx(1) = -(pLxd(2)-temp(1));
        % pLx(1) = 0;
        % ----------

        % -------
        % pLxd(1) = 0;
        % pLx(1) = 0;
        % pLx(1) = 0;
        
        % ---- just evolve x2
        % pLx(1) = 0;
        % pLxd(1) = 0;

        %make pseudo pLx and pLxd to use to evaluate NGN in the way the
        %pseudospectral method formulates it

        pLxd_ps = pLxd;
        pLx_ps = pLx;
        pLxd_ps(N/2) = zeros(N/2,1);
        pLx_ps  = zeros(length(pLx ),1);



        in2 = [X;in];
        get_EL = matlabFunction([pLx, pLxd],'vars',[tt,X',Xd',in',X0',Xf',Xd0',Xdf']);
        get_G = matlabFunction(G,'vars', {tt,X,in});
        get_f = matlabFunction(f,'vars',{tt,X});
        get_F = @(tt,X)(zeros(2,2)*X*tt + F); %challen quick modified since for single pendulum F is not dependent on any (X)
        get_H = matlabFunction(H,'vars',{tt,in2});
        get_L = matlabFunction(L,'vars',{tt,X,Xd,in});
        get_N_terms = matlabFunction([pLx_ps, pLxd_ps],'vars',[tt,X',Xd',in',X0',Xf',Xd0',Xdf']);
        
        
        get_EL1 = get_EL;
        get_G1 = get_G;
        get_f1 = get_f;
        get_F1 = get_F;
        get_H1 = get_H;
        get_L1 = get_L;
        N1 = N;
        M1 = M;
        
    else
        
        get_EL = get_EL1;
        get_G = get_G1;
        get_f = get_f1;
        get_F = get_F1;
        get_H = get_H1;
        get_L = get_L1;
        N = N1;
        M = M1;
        
    end
    
    rehash;
    
    
    end