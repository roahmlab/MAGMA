function coeffs = chebinterp(vals)

N = length(vals) - 1;

% normalization factor
barc = ones(N+1,1);
barc(1) = 2;
barc(end) = 2;

coeffs = zeros( size( vals ) );
for k = 0:N
    coeffs(k+1) = 2/(barc(k+1) * N) * cos( k * pi * (0:N)/N ) * (vals./barc);
end
