function [tau, f] = ID_passive( model, q, qd, qd_aux, qdd, f_ext )

% ID  Inverse Dynamics via Recursive Newton-Euler Algorithm
% but with auxiliary velocity input
% This is equivalent to H(q)*qdd + C(q,qd)*qd_aux + g(q)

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
  vJ_aux = S{i}*qd_aux(i);
  Xup{i} = XJ * model.Xtree{i};
  if model.parent(i) == 0
    v{i} = vJ;
    v_aux{i} = vJ_aux;
    a{i} = Xup{i}*(-a_grav) + S{i}*qdd(i);
  else
    v{i} = Xup{i}*v{model.parent(i)} + vJ;
    v_aux{i} = Xup{i}*v_aux{model.parent(i)} + vJ_aux;
    a{i} = Xup{i}*a{model.parent(i)} + S{i}*qdd(i) + crm(v_aux{i})*vJ;
  end
  f{i} = model.I{i}*a{i} + crf(v_aux{i})*model.I{i}*v{i};
end

if nargin == 6
  f = apply_external_forces( model.parent, Xup, f, f_ext );
end

for i = model.NB:-1:1
  tau(i,1) = S{i}' * f{i};
  if isfield(model, 'transmissionInertia')
    tau(i) = tau(i) + model.transmissionInertia(i) * qdd(i);
  end
  if isfield(model, 'damping')
    tau(i) = tau(i) + model.damping(i) * qd(i);
  end
  if isfield(model, 'friction') && abs(qd(i)) > 10^-8
    tau(i) = tau(i) + model.friction(i) * sign(qd(i));
  end
  
  if model.parent(i) ~= 0
    f{model.parent(i)} = f{model.parent(i)} + Xup{i}'*f{i};
  end
end
