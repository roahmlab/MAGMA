function  [hG, com, dhGdx, dcomdq] = differentiate_CMM( model, q, qd )

% CMM

if nargout > 2
    ifjacobian = true;
else
    ifjacobian = false;
end

N = model.NB;
SpaSize = size(model.I{1},1);

% variables that need to be differentiated:
% 1. Xup (Xup{i} -> q{i})
% 3. IC  (IC{i}  -> q{1:i})

Xup = cell(1,N);

if ifjacobian
    dXupdq = cell(1,N);
    
    for i = 1:N
        dXupdq{i} = initialize_array('number',[SpaSize,SpaSize]);
    end
end

for i = 1:N
  [ XJ, dXJdq, ~, S{i} ] = d_jcalc( model.jtype{i}, q(i) );
  Xup{i} = XJ * model.Xtree{i};
  
  if ifjacobian
    dXupdq{i} = dXJdq * model.Xtree{i};
  end
end

IC = model.I; % composite inertia calculation

if ifjacobian
    dICdq = cell(1,N);

    for i = N:-1:1
        dICdq{i} = initialize_array('number',[SpaSize,SpaSize,N]);
    end

    dICbasedq = initialize_array('number',[SpaSize,SpaSize,N]);
end

for i = model.NB:-1:1
  if model.parent(i) ~= 0
    IC{model.parent(i)} = IC{model.parent(i)} + Xup{i}'*IC{i}*Xup{i};

    if ifjacobian
        for j = N:-1:1
            if i == j
                dICdq{model.parent(i)}(:,:,j) = dICdq{model.parent(i)}(:,:,j) + dXupdq{i}'*IC{i}*Xup{i} + Xup{i}'*dICdq{i}(:,:,j)*Xup{i} + Xup{i}'*IC{i}*dXupdq{i};
            else
                dICdq{model.parent(i)}(:,:,j) = dICdq{model.parent(i)}(:,:,j) + Xup{i}'*dICdq{i}(:,:,j)*Xup{i};
            end
        end
    end
  end
end

ICbase = Xup{1}' * IC{1} * Xup{1};

if ifjacobian
    for j = N:-1:1
        if i == j
            dICbasedq(:,:,j) = dXupdq{i}'*IC{i}*Xup{i} + Xup{i}'*dICdq{i}(:,:,j)*Xup{i} + Xup{i}'*IC{i}*dXupdq{i};
        else
            dICbasedq(:,:,j) = Xup{i}'*dICdq{i}(:,:,j)*Xup{i};
        end
    end
end

hG = initialize_array('number',[6,1]);

if ifjacobian
    dhGdx = initialize_array('number',[6,2*N]);
end

XG = cell(1,N);

if ifjacobian
    dXGdq = cell(1,N);

    for i = N:-1:1
        dXGdq{i} = initialize_array('number',[SpaSize,SpaSize,N]);
    end
end

for i = 1:N
    if model.parent(i) == 0
        XG{i} = Xup{i};

        if ifjacobian
            dXGdq{i}(:,:,i) = dXupdq{i};
        end
    else
        XG{i} = Xup{i} * XG{model.parent(i)};

        if ifjacobian
            for j = 1:N
                if i == j
                    dXGdq{i}(:,:,j) = dXupdq{i}* XG{model.parent(i)} + Xup{i} * dXGdq{model.parent(i)}(:,:,j);
                else
                    dXGdq{i}(:,:,j) = Xup{i} * dXGdq{model.parent(i)}(:,:,j);
                end
            end
        end
    end

    AGi = XG{i}' * IC{i} * S{i};
    hG = hG + AGi * qd(i);

    if ifjacobian
        for j = 1:N
            dhGdx(:,j) = dhGdx(:,j) + dXGdq{i}(:,:,j)' * IC{i} * S{i} * qd(i) + XG{i}' * dICdq{i}(:,:,j) * S{i} * qd(i);
        end
        dhGdx(:,N+i) = dhGdx(:,N+i) + AGi;
    end
end

[~, com] = mcI(ICbase);

if ifjacobian
    m = ICbase(6,6);
    dmCdq = dICbasedq(1:3,4:6,:);
    dcomdq = 0.5 * [dmCdq(3,2,:) - dmCdq(2,3,:);
		            dmCdq(1,3,:) - dmCdq(3,1,:);
		            dmCdq(2,1,:) - dmCdq(1,2,:)] / m;
    dcomdq = squeeze(dcomdq);
end

% I don't know why add this line yet, but this gives the same result as pinocchio
hG(1:3) = hG(1:3) + cross(hG(4:6), com);

if ifjacobian
    dhGdx(3,:) = dhGdx(3,:) + dhGdx(4,:) .* com(2,:) - dhGdx(5,:) .* com(1,:);
    dhGdx(1,:) = dhGdx(1,:) + dhGdx(5,:) .* com(3,:) - dhGdx(6,:) .* com(2,:);
    dhGdx(2,:) = dhGdx(2,:) + dhGdx(6,:) .* com(1,:) - dhGdx(4,:) .* com(3,:);

    dhGdx(3,1:N) = dhGdx(3,1:N) + hG(4) .* dcomdq(2,:) - hG(5) .* dcomdq(1,:);
    dhGdx(1,1:N) = dhGdx(1,1:N) + hG(5) .* dcomdq(3,:) - hG(6) .* dcomdq(2,:);
    dhGdx(2,1:N) = dhGdx(2,1:N) + hG(6) .* dcomdq(1,:) - hG(4) .* dcomdq(3,:);
end

