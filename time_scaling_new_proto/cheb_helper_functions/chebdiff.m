function D = chebdiff(chebnodes, N_q)

D = zeros(N_q+1);
c = ones(size(chebnodes));
c(1) = 2;
c(end) = 2;

for i=1:(N_q+1)
    for j = 1:(N_q+1)
       if (i == 1 && j == 1)
           D(i,j) = (2 * N_q^2 + 1)/6;
       elseif( i == N_q+1 && j == N_q + 1)
           D(i,j) = -(2 * N_q^2 + 1)/6;
       elseif( i == j )
           D(i,j) = -chebnodes(i)/(2 * ( 1 - chebnodes(i)^2));
       else
           D(i,j) = c(i)/c(j) * (-1)^(i+j)/(chebnodes(i) - chebnodes(j));
       end
    end
end

