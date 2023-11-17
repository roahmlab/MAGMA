function [U,Ux,varargout] = pdentrp_AGHF_N_num_der(singular,m,xL,uL,xR,uR,xout)
%PDENTRP  Interpolation helper function for PDEPE.
%   [U,UX] = PDENTRP(M,XL,UL,XR,UR,XOUT) uses solution values UL at XL and UR at XR
%   for successive mesh points XL < XR to interpolate the solution values U and
%   the partial derivative with respect to x, UX, at arguments XOUT(i) with
%   XL <= XOUT(i) <= XR.  UL and UR are column vectors. Column i of the output
%   arrays U, UX correspond to XOUT(i).
%
%   See also PDEPE, PDEVAL, PDEODES.

%   Based on orginal function by Lawrence F. Shampine and Jacek Kierzenka
%   Copyright 1984-2013 The MathWorks, Inc.
%   $Revision: 1.5.4.4.54.1 $  $Date: 2013/09/27 03:10:22 $
%   Challen updated for AGHF on 11/15/23 

xout = xout(:)';
nout = length(xout);

singular = 1;

U = uL(:,ones(1,nout));
%Ux = zeros(size(U));
Ux = U*0;
Uxx = U*0;
uRL = uR - uL;
% Use singular interpolant on all subintervals.
if singular
  U  = U + uRL*((xout .^ 2 - xL^2) / (xR^2 - xL^2));
  Ux =     uRL*(2*xout / (xR^2 - xL^2));
  Uxx =    uRL*(2 / (xR^2 - xL^2));
  varargout{1} = Uxx;
else
  switch m
  case 0
    U  = U + uRL*( (xout - xL) / (xR - xL));
    Ux =     uRL*(ones(1,nout) / (xR - xL));
  case 1
    U  = U + uRL*(log(xout/xL) / log(xR/xL));
    Ux =     uRL*( (1 ./ xout) / log(xR/xL));
  case 2
    U  = U + uRL*((xR ./ xout) .* ((xout - xL)/(xR - xL)));
    Ux =     uRL*((xR ./ xout) .* (xL ./ xout)/(xR - xL));
  end
end

% %force UX(1:N/2) = U(N/2+1:N) since that's how our state is defined
% N = length(U);



