k2=500;
period=10;
reference=squeeze(sol(end,:,:))';
t=linspace(0,T*period/N,period);
smax2=1000;
s = [0 logspace(-4,log10(smax2),Ns-1)];
X=zeros(5,N+1);
X(:,1)=X0;
%more_t=linspace(0,1000,period);

tic;
for i=1:N/period
    X_curr=X(:,period*(i-1)+1);
    target=reference(:,period*i);
    hf_sol=pdepe(m,@(t,s,x,DxDt) func_acc_inputs_GHF(t,s,x,DxDt,k2),@(t) mypdexic_acc_input(t,X_curr,target,period),@(xl,ul,xr,ur,s) mypdexbc_acc_input(xl,ul,xr,ur,s,X_curr,target),t,s,opts);
    [z,dz]=pdeval(m,t,hf_sol(end,:,4),t);
    [w,dw]=pdeval(m,t,hf_sol(end,:,5),t);
    t_spent=toc
    %ndz=dz;ndw=dw;
    ndz=awgn(dz,10);
    ndw=awgn(dw,10);
    for j =1: period
        X(:,j+period*(i-1)+1) = X(:,j+period*(i-1)) + ([X(4,j+period*(i-1))*cos(X(3,j+period*(i-1))) X(4,j+period*(i-1))*sin(X(3,j+period*(i-1))) X(5,j+period*(i-1)) ndz(j) ndw(j)].')*T/N; % dynamics
    end
end;

%plot3(reference(1,:),reference(2,:),reference(3,:));
%hold on;
plot3(X(1,:),X(2,:),X(3,:))