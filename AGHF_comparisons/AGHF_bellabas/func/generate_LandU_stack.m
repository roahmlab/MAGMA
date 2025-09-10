function [L_cell, Lsum_arr, U_cell, U_int] = generate_LandU_stack (sol,intgrids,get_L,T,params,xpoints,get_f,N,get_F,varargin)
%This function goes through the evolution fof the AGHF along S and computes
%L(t,s),U(t,s) \int L and \int U at each s

if nargin < 8
    N = 4; % # of states
end

extra_args = 0;

%If using barrier function, input additional arguments to L
if nargin > 9
    extra_params = varargin{1};
    if ~isempty(extra_params('control_barr')) || ~isempty(extra_params('state_barr'))
        extra_args = 1;
        Xmax = extra_params('Xmax');
        Umax = extra_params('Umax');
    end
end

%manually set k terms to 0:  5
M=N/2 ; %inout dimension is typically half the state dimension
xpoints_new = intgrids;
s_length = length(sol(:,1,1));
L_cell = cell(s_length,1);
Larr = zeros(1,xpoints_new);
Lsum_arr = zeros(1,s_length);
xnew = linspace(0,T,xpoints_new);

p = zeros(N,xpoints_new);
x = linspace(0,T,xpoints); % discretization of the curve

budrift = zeros(M,xpoints_new); %input with only actuated joints
bufull = zeros(N,xpoints_new); %full input including pseudo input for unactuated joints
U_int = zeros(1,s_length); %store integral of u^2 at each s step
U_cell = cell(s_length,1); %store array of U's at each s step


for jj = 1:s_length
    for i = 1:N
        p(i,:) = spline(x, real(sol(jj,:,i)), xnew);
    end

    t0 = 0;
    drift0 = get_f(t0,p(:,1));
    dp = [drift0 diff(p.').'/(T/(xpoints_new-1))];

    for ii = 1 : xpoints_new
        tt = t0 + (ii-1)*(T/(xpoints_new-1));
        drift = get_f(tt,p(:,i));
        F = get_F(tt,p(:,i));
        bufull(:,i) = F^(-1) * ( dp(:,i) - drift );
        budrift(:,i)= bufull((end-M+1):end,i);
        if extra_args
            Larr(:,ii) = get_L(tt,p(:,ii),dp(:,ii),params',Xmax,Umax);
        else
            Larr(:,ii) = get_L(tt,p(:,ii),dp(:,ii),params');
        end
    end
%     Lsum_jj = sum(Larr*(xnew(2)-xnew(1)));
%     Lsum_jj = sum(Larr);

    fun = @(xval) sum((spline(x, bufull, xval)).^2);
    Uint_s = integral(fun,0,T);

    Lfun =  @(xval) spline(x, Larr, xval);
    Lsum_jj = integral(Lfun,0,T);
    
    L_cell{jj} = Larr;
    Lsum_arr(jj) = Lsum_jj;
    U_cell{jj} = budrift;
    U_int(jj) = Uint_s;

end

end
