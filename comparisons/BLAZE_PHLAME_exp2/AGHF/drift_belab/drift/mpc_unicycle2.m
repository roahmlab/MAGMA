k2=100;
horizon=20;
resolution=20;
reference=squeeze(sol(end,:,:))';
t=linspace(0,T*horizon/N,resolution);
smax2=2;
s = [0 logspace(-4,log10(smax),Ns/10-1)];
X=zeros(3,N-horizon+2);
X(:,1)=X0;
tic;
for i=1:N-horizon+1
    X_curr=X(:,i);
    target=reference(:,i+horizon-1);
    hf_sol=pdepe(m,@(t,s,x,DxDt) func_unicycle_GHF(t,s,x,DxDt,k2),@(t) mypdexic_unicycle(t,X_curr,target,T*horizon/N),@(xl,ul,xr,ur,s) mypdexbc_unicycle(xl,ul,xr,ur,s,X_curr,target),t,s,opts);
    
    [x, dx]=pdeval(m,t,hf_sol(end,:,1),t);
    [y, dy]=pdeval(m,t,hf_sol(end,:,2),t);
    [th, dth]=pdeval(m,t,hf_sol(end,:,3),t);
    
    t_spent=toc
    u1=cos(th(1)).*dx(1)+sin(th(1)).*dy(1);
    u2=dth(1);
    
    n_u1=awgn(u1,snr);
    n_u2=awgn(u2,snr);
    
    X(:,i+1) = X(:,i) + ( [cos(X(3,i)) sin(X(3,i)) 0]'*n_u1 + [0 0 1]'*n_u2 )*T/N; % dynamics
    end;
%plot3(reference(1,:),reference(2,:),reference(3,:));
%hold on;
plot3(X(1,:),X(2,:),X(3,:))