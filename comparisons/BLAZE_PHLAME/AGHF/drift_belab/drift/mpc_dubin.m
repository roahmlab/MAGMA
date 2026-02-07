k2=100;
period=10;
reference=squeeze(sol(end,:,:))';
t=linspace(0,T*period/N,period);
smax2=10;
s = [0 logspace(-4,log10(smax),Ns/10-1)];
X=zeros(3,N+1);
X(:,1)=X0;
tic;
for i=1:N/period
    X_curr=X(:,period*(i-1)+1);
    target=reference(:,period*i);
    hf_sol=pdepe(m,@(t,s,x,DxDt) func_1input_GHF(t,s,x,DxDt,k2),@(t) mypdexic_1input(t,X_curr,target,period),@(xl,ul,xr,ur,s) mypdexbc_1input(xl,ul,xr,ur,s,X_curr,target),t,s,opts);
    [th, control]=pdeval(m,t,hf_sol(end,:,3),t);
    t_spent=toc
    n_control=awgn(control,1);
    for j =1: period
        X(:,j+period*(i-1)+1) = X(:,j+period*(i-1)) + ( [cos(X(3,j+period*(i-1))) sin(X(3,j+period*(i-1))) 0].' + [0 0 1]'*n_control(j) )*T/N; % dynamics
    end
end;

%plot3(reference(1,:),reference(2,:),reference(3,:));
%hold on;
plot3(X(1,:),X(2,:),X(3,:))