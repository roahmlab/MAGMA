% mostly copied and modified from matlab's pdepe
function varargout = my_pdepe(m, pde, ic, bc, xmesh, t, options, varargin)
    nt = length(t); % number of discrete time points for time
    xmesh = xmesh(:); % mesh for space
    nx = length(xmesh); % number of discrete points for space

    % initialize the nx-1 pooints xi where functions will be evaluated
    % and as many coefficients in the difference formula as possible.
    xL = xmesh(1 : end - 1);
    xR = xmesh(2 : end);
    xM = xL + 0.5 * (xR-xL);

    xi = xM; % we will use central difference ?
    zeta = xi;
    xim = xi .^ m; % all ones ...
    
    zxmp1 = (zeta .^ (m + 1) - xL .^ (m + 1)) / (m + 1); % distances
    xzmp1 = (xR .^ (m + 1) - zeta .^ (m + 1)) / (m + 1); % distances

    % form the initial values with a column of unknown at each
    % mesh point and then reshape into a column vector
    temp = feval(ic, xmesh(1), varargin{:});
    npde = length(temp);
    y0 = zeros(npde, nx);
    y0(:, 1) = temp;
    for j = 2 : nx
        y0(:, j) = feval(ic, xmesh(j), varargin{:});
    end

    % obtain diagonal mass matrix
    [pL, qL, pR, qR] = feval(bc, xmesh(1), y0(:, 1), xmesh(nx), y0(:, nx), t(1), varargin{:});
    [U,Ux] = pdentrp_ces(m,xmesh(1),y0(:,1),xmesh(2),y0(:,2),xi(1));
    [c,f,s] = feval(pde, xi(1), t(1), U, Ux, varargin{:});
    D = ones(npde, nx);
    D(c == 0, 2:nx-1) = 0;
    D( qL == 0, 1) = 0;
    D( qR == 0, nx) = 0;
    M = spdiags( D(:), 0, npde*nx, npde*nx);

    % Construct block-diagonal pattern of Jacobian matrix
    S = kron( spdiags(ones(nx, 3), -1:1, nx, nx), ones(npde, npde));

    % extract relevant options and augment with new ones
    reltol = odeget(options,'RelTol',[]);
    abstol = odeget(options,'AbsTol',[]);
    normcontrol = odeget(options,'NormControl',[]);
    initialstep = odeget(options,'InitialStep',[]);
    maxstep = odeget(options,'MaxStep',[]);
    opts = odeset('RelTol', reltol, 'AbsTol', abstol, ...
                  'NormControl',normcontrol, 'InitialStep', initialstep, ...
                  'MaxStep', maxstep, 'Mass', M, 'JPattern', S);

    % Call the solver
    [t, y] = ode15s(@pdeodes, t, y0(:), opts);

    % process the solution
    sol = zeros(nt,nx,npde);
    for i = 1:npde
      sol(:,:,i) = y(:,i:npde:end);
    end
    varargout{1} = sol;
%---------------------------------------------------------------------------
% Nested functions
%---------------------------------------------------------------------------
    function dudt = pdeodes(tnow, y)
        % Assemble the difference equations and evaluate the time
        % derivatives for the ODE system.

        u = reshape(y, npde, nx);
        up = zeros(npde, nx); % where we will store du / dt

        % first point in space
        [U, Ux] = pdentrp_ces(m, xmesh(1), u(:, 1), xmesh(2), u(:, 2), xi(1));
        [cL, fL, sL] = feval(pde, xi(1), tnow, U, Ux, varargin{:});
        % evaluate the boundary conditions
        [pL, qL, pR, qR] = feval(bc, xmesh(1), u(:, 1), xmesh(nx), u(:, nx), tnow, varargin{:});

        % Left boundary
        up(:, 1) = pL;
        % idx = (qL ~= 0 );
        % denom = (qL(idx)/xmesh(1)^m) .* (zxmp1(1)*cL(idx));
        % denom(denom == 0) = 1;
        % up(idx,1) = ( pL(idx) + (qL(idx)/xmesh(1)^m) .* ...
        %               (xim(1)*fL(idx) + zxmp1(1)*sL(idx))) ./ denom;

        % Interior points
        for ii = 2 : nx - 1
            [U, Ux] = pdentrp_ces(m, xmesh(ii), u(:, ii), xmesh(ii+1), u(:, ii+1), xi(ii));
            [cR, fR, sR] = feval(pde, xi(ii), tnow, U, Ux, varargin{:});

            % to approximate the derivative it appears to use center
            % difference. However, it doesn't seem to be dividing
            % by delta x or something linke that.
            % to approximate c() and s() at the mesh point I do not know 
            % what is being used
            denom = zxmp1(ii) * cR + xzmp1(ii-1) * cL;
            denom(denom == 0) = 1; % to avoid dividing by zero?
            up(:, ii) = ((xim(ii) * fR - xim(ii-1) * fL) + ...
                          (zxmp1(ii) * sR + xzmp1(ii-1) * sL)) ./ denom;

            % up(1, ii) = 0.0;
            % up(2, ii) = 0.0;

            cL = cR;
            fL = fR;
            sL = sR;
        end
        
        
        % right boundary
        up(:, nx) = pR;
        dudt = up(:);
    end

    function [U, Ux] = pdentrp_ces(m, xL, uL, xR, uR, xout)
        % [U, Ux] = pdentrp_ces(m, xL, uL, xR, uR, xout) uses solution
        % values uL at xL and uR at xR for successive mesh points xL < xR
        % to interpolate the solution values U and the partial derivative
        % with respect to x, Ux, at argument xout(i) with
        % xL <= xout <= xR.
        % Inputs:
        % -------
        % uL and uR are column vectors.
        % Outputs:
        % Column i of the output arrays U, Ux corresponds to xout(i)
        
        xout = xout(:)';
        nout = length(xout);
        U = uL(:, ones(1, nout));
        Ux = zeros(size(U));
        uRL = uR - uL;
        % use singular interpolant on all subintervals
        if m == 0
            U = U + uRL * ( (xout - xL) / (xR - xL));
            Ux =    uRL * ( ones(1, nout) / (xR - xL));
        else
            error('Only implemented for m=0');
        end
    end

end














































