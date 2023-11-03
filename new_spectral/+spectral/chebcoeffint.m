function [ coeffs_xint, val_xint ] = chebcoeffint( coeffs, x0, xf, t, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all )

    % this function computes the coefficients of the integral of the chebyshev polynomial described
    % by coeffs while ensuring it satisfies the boundary conditions of x0 at -1
    % and xf at 1 and evaluates that new function at t
    
    N = length( coeffs ); % note this doesn't include c0 thru c3 in coeffs and doesn't include 
                          % the integration constant
    
    % computing coefficients of x1
    coeffs_xint = zeros( N + 4, 1 );
    coeffs_xint( 5:end )  = coeffs;
    
    % computing coefficients of x2, x2 is the time derivative of x1
    coeffs_x = coeffs_xint( 2 : end );
    
    % solving for coefficients that are fixed becasue x1(-1), x1(1) and x2(-1)
    % and x2(1) are given by x0 and xf
    b = zeros( 4, 1 );
    A = zeros( 4 );

    b( 1 ) = -Int_optcoeffs( -1, coeffs_x ) + x0(1);
    A( 1, 1 ) = 1;  
    A( 1, 2:4 ) = Int_bccoeffs( -1 );
    
    b( 2 ) = -Int_optcoeffs( 1, coeffs_x ) + xf(1);
    A( 2, 1 ) = 1; 
    A( 2, 2:4 ) = Int_bccoeffs( 1 );
    
    b( 3 ) = -x_optcoeffs( -1, coeffs_x ) + x0(2);
    A( 3, 2:4 ) = x_bccoeffs( -1 );
        
    b( 4 ) = -x_optcoeffs( 1, coeffs_x ) + xf(2);
    A( 4, 2:4 ) = x_bccoeffs( 1 );
    
    coeffs_xint( 1:4 ) = A\b;
    
    % computing val_xint evaluated at t
    val_xint = [ ones( size( t ) ) Int_all( t ) ] * coeffs_xint;
    
    
    % bcm1 = cos(acos(-1)*[0:N+1]); %% need to compute N+1 for the integral formula for xint
    % bcp1 = cos(acos(1)*[0:N+1]);  %% need to compute N+1 for the integral formula for xint
    % 
    % stupidm1 = 1./(2*[3:N+1]) .* bcm1(3:N+1) - 1./(2*[1:N-1]) .* bcm1(1:N-1);
    % stupidp1 = 1./(2*[3:N+1]) .* bcp1(3:N+1) - 1./(2*[1:N-1]) .* bcp1(1:N-1);
    
    % b = zeros(2,1);
    % b(1) = -[ 1/2 stupidm1 ] * coeffs_xint( 3:end ) + x0;
    % b(2) = -[ 1/2 stupidp1 ] * coeffs_xint( 3:end ) + xf;
    % 
    % A = zeros(2,2);
    % A( 1, 1 ) = 1; 
    % A( 2, 1 ) = 1;
    % A( 1, 2 ) = -1;
    % A( 2, 2 ) = 1;
    % 
    % coeffs_xint( 1:2 ) = A\b;
    % 
    % % computing val_xint evaluated at t
    % phi_t = cos(acos(t)*[0:N+1]); %% need to compute N+1 for the integral formula for x1
    % g_it = phi_t(:, 3:N+1) * diag( 1./(2*[3:N+1]) )  - phi_t(:, 1:N-1) * diag( 1./(2*[1:N-1]) );
    % val_xint = [ ones( size( t ) ) t 1/2*t.^2 g_it ] * coeffs_xint;