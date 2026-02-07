function [ T, dT, ddT, dddT ] = cheb_poly(  N, s )


% normalization factor
barc = ones(1,N+1);
barc(1) = 2;
barc(end) = 2;

coeffs_mat = zeros( N+1 );
for k = 0:N
    coeffs_mat(k+1,:) =  2/(barc(k+1) * N) * cos( k * pi * (0:N)/N )./barc;
end

syms r;
Tfunc = matlabFunction( chebyshevT(0:N,r) , 'Vars', r );
dTfunc = matlabFunction( diff(chebyshevT(0:N,r),r,1), 'Vars', r );
ddTfunc = matlabFunction( diff(chebyshevT(0:N,r),r,2), 'Vars', r );
dddTfunc = matlabFunction( diff(chebyshevT(0:N,r),r,3), 'Vars', r );

T  = apply_func_to_vector(Tfunc,s) * coeffs_mat;
dT = apply_func_to_vector(dTfunc,s) * coeffs_mat;
ddT = apply_func_to_vector(ddTfunc,s) * coeffs_mat;
dddT = apply_func_to_vector(dddTfunc,s) * coeffs_mat;
