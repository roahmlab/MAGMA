function [H,dHdq,ddHddq] = get_D_derivs(model, q)

%This function uses a modified version of the CRBA to get the 
% first and 2nd derivativederivatives of the mass matrix H

if nargout >= 2
    ifjacobian = true;
else
    ifjacobian = false;
end

if nargout == 3
    ifhessian = true;
else
    ifhessian = false;
end

if isa(q, 'sym')
    input_type = 'sym';
else
    if isa(q, 'intval')
        input_type = 'intval';
    else
        input_type = 'number';
    end
end

if ifhessian
    ifjacobian = true;
end

N = model.NB;
SpaSize = size(model.I{1},1);

% variables that need to be differentiated:
% 1. Xup (Xup{i} -> q{i})
% 2. IC  (IC{i}  -> q{1:i})

Xup = cell(1,N);

if ifjacobian
    dXupdq = cell(1,N);
   
    for i = 1:N
        dXupdq{i} = initialize_array(input_type,[SpaSize,SpaSize]);
    end

end

if ifhessian
    ddXupddq = cell(1,N);

    for i = 1:N
        ddXupddq{i} = initialize_array(input_type,[SpaSize,SpaSize]);
    end

end

for i = 1:N
  [ XJ, dXJdq, ddXJddq, S{i} ] = d_jcalc( model.jtype{i}, q(i) );
  Xup{i} = XJ * model.Xtree{i};
  
  if ifjacobian
    dXupdq{i} = dXJdq * model.Xtree{i};
  end
  
  if ifhessian
    ddXupddq{i} = ddXJddq * model.Xtree{i};
  end
  
end

IC = model.I;				% composite inertia calculation

if ifjacobian
    dICdq = cell(1,N);

    for i = N:-1:1
        dICdq{i} = initialize_array(input_type,[SpaSize,SpaSize,N]);
    end
end

if ifhessian
    ddICddq = cell(1,N);
    
    for i = N:-1:1
        ddICddq{i} = initialize_array(input_type,[SpaSize,SpaSize,N,N]);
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
    
    if ifhessian
        for k1 = N:-1:1
          for k2 = N:-1:k1
            if k1 == k2
              if k1 == i
                ddICddq{model.parent(i)}(:,:,k1,k2) = ddICddq{model.parent(i)}(:,:,k1,k2) + ddXupddq{i}'*IC{i}*Xup{i} + dXupdq{i}'*dICdq{i}(:,:,k2)*Xup{i} + dXupdq{i}'*IC{i}*dXupdq{i} + ... 
                                                    dXupdq{i}'*dICdq{i}(:,:,k1)*Xup{i} + Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i} + Xup{i}'*dICdq{i}(:,:,k1)*dXupdq{i} + ...
                                                    dXupdq{i}'*IC{i}*dXupdq{i} + Xup{i}'*dICdq{i}(:,:,k2)*dXupdq{i} + Xup{i}'*IC{i}*ddXupddq{i};
              else
                ddICddq{model.parent(i)}(:,:,k1,k2) = ddICddq{model.parent(i)}(:,:,k1,k2) + Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i};   
              end
            else
              if k1 == i
                ddICddq{model.parent(i)}(:,:,k1,k2) = ddICddq{model.parent(i)}(:,:,k1,k2) + dXupdq{i}'*dICdq{i}(:,:,k2)*Xup{i} + Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i} + Xup{i}'*dICdq{i}(:,:,k2)*dXupdq{i};  
              else
                if k2 == i
                  ddICddq{model.parent(i)}(:,:,k1,k2) = ddICddq{model.parent(i)}(:,:,k1,k2) + dXupdq{i}'*dICdq{i}(:,:,k1)*Xup{i} + Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i} + Xup{i}'*dICdq{i}(:,:,k1)*dXupdq{i};   
                else
                  ddICddq{model.parent(i)}(:,:,k1,k2) = ddICddq{model.parent(i)}(:,:,k1,k2) + Xup{i}'*ddICddq{i}(:,:,k1,k2)*Xup{i};    
                end
              end
              
              ddICddq{model.parent(i)}(:,:,k2,k1) = ddICddq{model.parent(i)}(:,:,k1,k2);
            end
          end
        end
    end
  end
end

H = initialize_array(input_type,[N,N]);

if ifjacobian
    dHdq = initialize_array(input_type,[N,N,N]);
end

if ifhessian
    ddHddq = initialize_array(input_type,[N,N,N,N]);
end

for i = 1:N
  fh = IC{i} * S{i};
  
  if ifjacobian
      dfhdq = initialize_array(input_type,[SpaSize,N]);
      
      for k = 1:N
        dfhdq(:,k) = dICdq{i}(:,:,k) * S{i};
      end
  end
  
  if ifhessian
      ddfhddq = initialize_array(input_type,[SpaSize,N,N]);
      
      for k1 = 1:N
        for k2 = 1:k1
          ddfhddq(:,k1,k2) = ddICddq{i}(:,:,k1,k2) * S{i};
          
          if k1 ~= k2
            ddfhddq(:,k2,k1) = ddfhddq(:,k1,k2);
          end
        end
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
  
  if ifhessian
      for k1 = 1:N
        for k2 = 1:k1
          ddHddq(i,i,k1,k2) = S{i}' * ddfhddq(:,k1,k2);
          
          if k1 ~= k2
            ddHddq(i,i,k2,k1) = ddHddq(i,i,k1,k2);
          end
        end
      end 
  end
  
  j = i;
  while model.parent(j) > 0
    if ifhessian
        for k1 = N:-1:1
          for k2 = N:-1:k1
            if k1 == k2
              if k1 == j
                ddfhddq(:,k1,k2) = ddXupddq{j}' * fh + dXupdq{j}' * dfhdq(:,k2) + dXupdq{j}' * dfhdq(:,k1) + Xup{j}' * ddfhddq(:,k1,k2);  
              else
                ddfhddq(:,k1,k2) = Xup{j}' * ddfhddq(:,k1,k2);   
              end
            else
              if k1 == j
                ddfhddq(:,k1,k2) = dXupdq{j}' * dfhdq(:,k2) + Xup{j}' * ddfhddq(:,k1,k2);
              else
                if k2 == j
                  ddfhddq(:,k1,k2) = dXupdq{j}' * dfhdq(:,k1) + Xup{j}' * ddfhddq(:,k1,k2);
                else
                  ddfhddq(:,k1,k2) = Xup{j}' * ddfhddq(:,k1,k2);
                end
              end
              
              ddfhddq(:,k2,k1) = ddfhddq(:,k1,k2);
            end
          end
        end
    end
    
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
    
    if ifhessian
      for k1 = 1:N
        for k2 = 1:k1
          ddHddq(i,j,k1,k2) = S{j}' * ddfhddq(:,k1,k2);
          ddHddq(j,i,k1,k2) = ddHddq(i,j,k1,k2);
          
          if k1 ~= k2
            ddHddq(i,j,k2,k1) = ddHddq(i,j,k1,k2);
            ddHddq(j,i,k2,k1) = ddHddq(j,i,k1,k2);
          end
        end
      end 
    end
  end
end
