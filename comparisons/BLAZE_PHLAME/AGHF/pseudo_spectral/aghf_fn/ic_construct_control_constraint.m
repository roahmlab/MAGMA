function init_coeffs = ic_construct_control_constraint(D_helper,x0,xf,N,NB)

c = zeros(NB*(N+1)+1,1);
c(end) = 1;
% Aeq = zeros( (2+2+2)*NB, (N+1)*2+1 );
Aeq = zeros( (2+2+2)*NB, (N+1)*NB+1 );
beq = zeros( (2+2+2)*NB, 1 );

blkD = cell(1,NB);
for i = 1:NB
    blkD{i} = D_helper;
end
D = blkdiag(blkD{:});
D2 = D^2;
D3 = D^3;

for i = 1:NB
    Aeq(4 * (i-1) + 1, 1:end-1) = D((N+1) * (i-1) + 1,:);
    Aeq(4 * (i-1) + 2, 1:end-1) = D((N+1) * (i-1) + N+1,:);
    Aeq(4 * (i-1) + 3, (N + 1) * (i-1) + 1 ) = 1;
    Aeq(4 * (i-1) + 4, (N + 1) * (i-1) + N+1 ) = 1;

    % adding constraints for qddd to ensure that the dynamics at the
    % boundary are zero
    Aeq(4 * (i-1) + 5, 1:end-1) = D3((N+1) * (i-1) + 1,:);
    Aeq(4 * (i-1) + 6, 1:end-1) = D3((N+1) * (i-1) + N+1,:);

    beq(4 * (i-1) + 1) = xf(NB + i);
    beq(4 * (i-1) + 2) = x0(NB + i);
    beq(4 * (i-1) + 3) = xf(i);
    beq(4 * (i-1) + 4) = x0(i);
end

% bounding the input (rudimentarily by bounding qdd)
% Aineq = zeros(2*2*(N+1),(N+1)*2 + 1);
Aineq = zeros(2*NB*(N+1),(N+1)*NB + 1);
Aineq(1:(NB*(N+1)),1:end-1) = D2;
Aineq(1:(NB*(N+1)),end) = -ones((N+1)*NB, 1);
Aineq((NB*(N+1)+1):end,1:(end-1)) = -D2;
Aineq((NB*(N+1)+1):end,end) = -ones((N+1)*NB, 1);

bineq = zeros(2*NB*(N+1),1);

lb = [ones((N+1)*NB,1) * min([x0;xf]); -Inf];
ub = [ones((N+1)*NB,1) * max([x0;xf]); Inf];

out = linprog(c,Aineq,bineq,Aeq,beq,lb,ub);

init_coeffs = out(1:NB*(N+1));