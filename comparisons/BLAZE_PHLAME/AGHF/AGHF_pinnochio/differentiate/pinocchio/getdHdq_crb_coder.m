function [H,dHdq] = getdHdq_crb_coder(N, jtype, Xtree, parent, I, transmissionInertia, q, qd)
%A function to get the mass matrix and it's derivative based featherstone's
%implementation of the Composite Rigid Body Algorithm. This function has
%been modified to be able to be acccepted by matlab coder.

SpaSize = 6;

input_type = 'number';

a_grav = [0;0;0;0;0;-9.806]; % get_gravity(model);%get_gravity(model);

% variables that need to be differentiated:
% 1. Xup (Xup{i} -> q{i})
% 2. fvp (fvp{i} -> q{1:i}, qd{1:i})
% 3. IC  (IC{i}  -> q{1:i})

Xup = cell(1,N);
v = cell(1,N);
fvp = cell(1,N);
S = zeros(SpaSize,N);


dXupdq = cell(1,N);
dvdx = cell(1,N);
dfvpdx = cell(1,N);

for i = 1:N
    Xup{i} = zeros([SpaSize,SpaSize]);
    v{i} = zeros([SpaSize,1]);
    fvp{i} = zeros([SpaSize,1]);
    dXupdq{i} = zeros([SpaSize,SpaSize]);
    dvdx{i} = zeros([SpaSize,2*N]);
    dfvpdx{i} = zeros([SpaSize,2*N]);

end

XJ = zeros([SpaSize,SpaSize]);
dXJdq = zeros([SpaSize,SpaSize]);


for i = 1:N
%     switch jtype{i}
%       case 'x'
%         jt = 'Rx';
%       case 'y'
%         jt = 'Ry';
%       case 'z'
%         jt = 'Rz';
%       case 'a'
%         jt = '-Rx';
%       case 'b'
%         jt = '-Ry';
%       case 'c'
%         jt = '-Rz';
%       otherwise
%         error('Unrecognized joint type!');
%     end

  jt = jtype{i};
  [ XJ, dXJdq, ddXJddq, S(:,i) ] = d_jcalc( jt, q(i) );
  coder.varsize('Xj', [6,6], [0,0]);
  coder.varsize('dXjdq', [6,6], [0,0]);
  
  vJ = S(:,i)*qd(i);
  Xup{i} = XJ * Xtree{i};
  

  dXupdq{i} = dXJdq * Xtree{i};

  
  if parent(i) == 0
    v{i} = vJ;
    dvdx{i}(:,i + N) = S(:,i);
    
  else
    v{i} = Xup{i}*v{parent(i)} + vJ;
    

    for k = 1:N 
      if k == i
        dvdx{i}(:,k) = dXupdq{i}*v{parent(i)} + Xup{i}*dvdx{parent(i)}(:,k);  
        dvdx{i}(:,k + N) = Xup{i}*dvdx{parent(i)}(:,k + N) + S(:,i);
      else
        dvdx{i}(:,k) = Xup{i}*dvdx{parent(i)}(:,k);
        dvdx{i}(:,k + N) = Xup{i}*dvdx{parent(i)}(:,k + N);
      end
    end

                            
  end
  

end

IC = I;				% composite inertia calculation


dICdq = cell(1,N);

for i = N:-1:1
    dICdq{i} = zeros([SpaSize,SpaSize,N]);
end



for i = N:-1:1
  if parent(i) ~= 0
    IC{parent(i)} = IC{parent(i)} + Xup{i}'*IC{i}*Xup{i};
    

    for j = N:-1:1
        if i == j
            dICdq{parent(i)}(:,:,j) = dICdq{parent(i)}(:,:,j) + dXupdq{i}'*IC{i}*Xup{i} + Xup{i}'*dICdq{i}(:,:,j)*Xup{i} + Xup{i}'*IC{i}*dXupdq{i};
        else
            dICdq{parent(i)}(:,:,j) = dICdq{parent(i)}(:,:,j) + Xup{i}'*dICdq{i}(:,:,j)*Xup{i};
        end
    end

    
  end
end

H = zeros([N,N]);
dHdq = zeros([N,N,N]);

for i = 1:N
  fh = IC{i} * S(:,i);
  

  dfhdq = zeros([SpaSize,N]);
  
  for k = 1:N
    dfhdq(:,k) = dICdq{i}(:,:,k) * S(:,i);
  end

  

  H(i,i) = S(:,i)' * fh + transmissionInertia{i};


  for k = 1:N
    dHdq(i,i,k) = S(:,i)' * dfhdq(:,k);
  end
 
  j = i;
  while parent(j) > 0
    
    for k = 1:N
      if k == j
        dfhdq(:,k) = dXupdq{j}' * fh + Xup{j}' * dfhdq(:,k);
      else
        dfhdq(:,k) = Xup{j}' * dfhdq(:,k);
      end
    end

    
    fh = Xup{j}' * fh;
    j = parent(j);
    H(i,j) = S(:,j)' * fh;
    H(j,i) = H(i,j);
    

    for k = 1:N
      dHdq(i,j,k) = S(:,j)' * dfhdq(:,k);
      dHdq(j,i,k) = dHdq(i,j,k);
    end

    
  end
end
