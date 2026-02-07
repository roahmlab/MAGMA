function cheb_t = compute_cheb_t(p)
    % compute_cheb_t Compute Chebyshev nodes for polynomial degree p.
    %   cheb_t = compute_cheb_t(p) returns a 1-by-(p+1) array of Chebyshev nodes 
    %   ranging from 1 to -1.
    %
    %   Args:
    %       p (integer): Polynomial degree.
    %
    %   Returns:
    %       cheb_t (1 x (p+1) double): Chebyshev nodes.

    cheb_t = cos(pi * (0:p) / p);
end