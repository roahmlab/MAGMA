function u0 = ic_base(x, X)
% x is time
% X is the first column is the initial condition
% X's second column is the final condition

X0 = X(:,1);
Xf = X(:,end);
N = length(X(1,:));
n = length(X(:,1));
T=2;

if ( N <= 2) % if only boundary condition are specified, use a stright line
    % u0=X0+(Xf-X0)*(x/T) + 0.00*sin(x/T*2*pi)*ones(n,1);
    fprintf("N<=2 not currently handled.\n");
else % else if a initial guess curve is specified
    for i=1:n
        u0(i)=interp1( linspace(0, T, N), X(i,:), x/T);
    end
end

end
