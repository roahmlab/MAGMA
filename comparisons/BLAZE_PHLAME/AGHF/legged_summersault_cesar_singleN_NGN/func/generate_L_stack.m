function [L_cell, Lsum_arr] = generate_L_stack (sol,intgrids,get_L,T,params,xpoints,get_f,N)

if nargin < 8
    N = 4; % # of states
end

%manually set k terms to 0:  5

xpoints_new = intgrids;
s_length = length(sol(:,1,1));
L_cell = cell(s_length,1);
Larr = zeros(1,xpoints_new);
Lsum_arr = zeros(1,s_length);
xnew = linspace(0,T,xpoints_new);
p = zeros(N,xpoints_new);
x = linspace(0,T,xpoints); % discretization of the curve


for jj = 1:s_length
    for i = 1:N
        p(i,:) = spline(x, real(sol(jj,:,i)), xnew);
    end

    t0 = 0;
    drift0 = get_f(t0,p(:,1));
    dp = [drift0 diff(p.').'/(T/(xpoints_new-1))];

    for ii = 1 : xpoints_new
        tt = t0 + (ii-1)*(T/(xpoints_new-1));
        Larr(:,ii) = get_L(tt,p(:,ii),dp(:,ii),params');
    end
    Lsum_jj = sum(Larr*(xnew(2)-xnew(1)));
%     Lsum_jj = sum(Larr);
    L_cell{jj} = Larr;
    Lsum_arr(jj) = Lsum_jj;

end
