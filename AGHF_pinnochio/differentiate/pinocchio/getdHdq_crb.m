function [H,dHdq] = getdHdq_crb(model, q, qd)
%A function to get the mass matrix and it's derivative based featherstone's
%implementation of the Composite Rigid Body Algorithm

ifjacobian = true;

if isa(q, 'sym')
    input_type = 'sym';
else
    if isa(q, 'intval')
        input_type = 'intval';
    else
        input_type = 'number';
    end
end

N = model.NB;
SpaSize = size(model.I{1},1);

a_grav = get_gravity(model);

% variables that need to be differentiated:
% 1. Xup (Xup{i} -> q{i})
% 2. fvp (fvp{i} -> q{1:i}, qd{1:i})
% 3. IC  (IC{i}  -> q{1:i})

Xup = cell(1,N);
v = cell(1,N);
avp = cell(1,N);
fvp = cell(1,N);

if ifjacobian
    dXupdq = cell(1,N);
    dvdx = cell(1,N);
    dfvpdx = cell(1,N);
    
    for i = 1:N
        dXupdq{i} = initialize_array(input_type,[SpaSize,SpaSize]);
    end

    for i = 1:N
        dvdx{i} = initialize_array(input_type,[SpaSize,2*N]);
    end

    for i = 1:N
        dfvpdx{i} = initialize_array(input_type,[SpaSize,2*N]);
    end
end


for i = 1:N
  [ XJ, dXJdq, ddXJddq, S{i} ] = d_jcalc( model.jtype{i}, q(i) );
  vJ = S{i}*qd(i);
  Xup{i} = XJ * model.Xtree{i};
  
  if ifjacobian
    dXupdq{i} = dXJdq * model.Xtree{i};
  end
  
  if nargout > 1
      if model.parent(i) == 0
        v{i} = vJ;
        avp{i} = Xup{i} * -a_grav;
        
        if ifjacobian
          dvdx{i}(:,i + N) = S{i};
        end
        

      else
        v{i} = Xup{i}*v{model.parent(i)} + vJ;
        
        if ifjacobian
            for k = 1:N 
              if k == i
                dvdx{i}(:,k) = dXupdq{i}*v{model.parent(i)} + Xup{i}*dvdx{model.parent(i)}(:,k);  
                dvdx{i}(:,k + N) = Xup{i}*dvdx{model.parent(i)}(:,k + N) + S{i};
              else
                dvdx{i}(:,k) = Xup{i}*dvdx{model.parent(i)}(:,k);
                dvdx{i}(:,k + N) = Xup{i}*dvdx{model.parent(i)}(:,k + N);
              end
            end
        end
                                
      end
      
  end
end

IC = model.I;				% composite inertia calculation

if ifjacobian
    dICdq = cell(1,N);

    for i = N:-1:1
        dICdq{i} = initialize_array(input_type,[SpaSize,SpaSize,N]);
    end
end


for i = N:-1:1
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

H = initialize_array(input_type,[N,N]);

if ifjacobian
    dHdq = initialize_array(input_type,[N,N,N]);
end

for i = 1:N
  fh = IC{i} * S{i};
  
  if ifjacobian
      dfhdq = initialize_array(input_type,[SpaSize,N]);
      
      for k = 1:N
        dfhdq(:,k) = dICdq{i}(:,:,k) * S{i};
      end
  end
  
  if isfield(model, 'transmissionInertia')
    H(i,i) = S{i}' * fh + model.transmissionInertia(i);
  else
    H(i,i) = S{i}' * fh;
  end
  
  if ifjacobian
      for k = 1:N
        dHdq(i,i,k) = S{i}' * dfhdq(:,k);
      end
  end
  
  
  j = i;
  while model.parent(j) > 0
    
    if ifjacobian
        for k = 1:N
          if k == j
            dfhdq(:,k) = dXupdq{j}' * fh + Xup{j}' * dfhdq(:,k);
          else
            dfhdq(:,k) = Xup{j}' * dfhdq(:,k);
          end
        end
    end
    
    fh = Xup{j}' * fh;
    j = model.parent(j);
    H(i,j) = S{j}' * fh;
    H(j,i) = H(i,j);
    
    if ifjacobian
      for k = 1:N
        dHdq(i,j,k) = S{j}' * dfhdq(:,k);
        dHdq(j,i,k) = dHdq(i,j,k);
      end
    end
    
  end
end
