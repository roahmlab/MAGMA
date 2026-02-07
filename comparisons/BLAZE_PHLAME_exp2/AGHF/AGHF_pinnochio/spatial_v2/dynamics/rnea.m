function  tau = rnea( model, q, qd, qda, qdd, f_ext )

% ID  Inverse Dynamics via Recursive Newton-Euler Algorithm
% ID(model,q,qd,qdd,f_ext) calculates the inverse dynamics of a kinematic
% tree via the recursive Newton-Euler algorithm.  q, qd and qdd are vectors
% of joint position, velocity and acceleration variables; and the return
% value is a vector of joint force variables.  f_ext is an optional
% argument specifying the external forces acting on the bodies.  It can be
% omitted if there are no external forces.  The format of f_ext is
% explained in the source code of apply_external_forces.

a_grav = get_gravity(model);

for i = 1:model.NB
  [ XJ, S{i} ] = jcalc( model.jtype{i}, q(i) );
  vJ = S{i}*qd(i);
  vJa = S{i}*qda(i);
  Xup{i} = XJ * model.Xtree{i};
  if model.parent(i) == 0
    v{i} = vJ;
    va{i} = vJa;
    a{i} = Xup{i}*(-a_grav) + S{i}*qdd(i);
  else
    v{i} = Xup{i}*v{model.parent(i)} + vJ;
    va{i} = Xup{i}*va{model.parent(i)} + vJa;
    a{i} = Xup{i}*a{model.parent(i)} + S{i}*qdd(i) + crm(v{i})*vJa;
  end
 
  fprintf('%d\n', i - 1);
  fprintf('%f %f %f\n', va{i}(1), va{i}(2), va{i}(3));
  fprintf('%f %f %f\n', va{i}(4), va{i}(5), va{i}(6));
  fprintf('\n');

  f{i} = model.I{i}*a{i} + crf(v{i})*model.I{i}*v{i};
end

if nargin == 6
  f = apply_external_forces( model.parent, Xup, f, f_ext );
end

for i = model.NB:-1:1
  tau(i,1) = S{i}' * f{i};
  if isfield(model, 'transmissionInertia')
    tau(i) = tau(i) + model.transmissionInertia{i} * qdd(i);
  end
  if isfield(model, 'damping')
    tau(i) = tau(i) + model.damping{i} * qd(i);
  end
  if isfield(model, 'friction') && abs(qd(i)) > 10^-8
    tau(i) = tau(i) + model.friction{i} * sign(qd(i));
  end
  
  if model.parent(i) ~= 0
    f{model.parent(i)} = f{model.parent(i)} + Xup{i}'*f{i};
  end
end
