clear; clc;

%% initilization
robot_name = 'kinova';

model = create_model_from_urdf([robot_name, '.urdf']);
model = filter_Xtree_zero(model);
if isfield(model, 'transmissionInertia')
    model = rmfield(model, 'transmissionInertia');
end
if isfield(model, 'damping')
    model = rmfield(model, 'damping');
end
if isfield(model, 'friction')
    model = rmfield(model, 'friction');
end

filename = [robot_name, '_ID_passive.m'];

q = sym('q', [model.NB,1], 'real');
cosq = sym('cosq', [model.NB,1], 'real');
sinq = sym('sinq', [model.NB,1], 'real');
qd = sym('qd', [model.NB,1], 'real');
qd_aux = sym('qd_aux', [model.NB,1], 'real');
qdd = sym('qdd', [model.NB,1], 'real');

a_grav = get_gravity(model);

%% forward loop
v_sym = cell(1, model.NB);
v_aux_sym = cell(1, model.NB);
a_sym = cell(1, model.NB);
Xup_sym = cell(1, model.NB);
f_sym = cell(1, model.NB);

v_expr = cell(1, model.NB);
v_aux_expr = cell(1, model.NB);
a_expr = cell(1, model.NB);
Xup_expr = cell(1, model.NB);
f_expr = cell(1, model.NB);

for i = 1:model.NB
    % define parent variables in a for loop
    v_model_parent = sym(['v', num2str(model.parent(i)), '_'], [6,1], 'real');
    v_aux_model_parent = sym(['v_aux', num2str(model.parent(i)), '_'], [6,1], 'real');
    a_model_parent = sym(['a', num2str(model.parent(i)), '_'], [6,1], 'real');

    if model.parent(i) ~= 0
        v_model_parent(simplify(v_sym{model.parent(i)} == 0)) = 0;
        v_aux_model_parent(simplify(v_aux_sym{model.parent(i)} == 0)) = 0;
        a_model_parent(simplify(a_sym{model.parent(i)} == 0)) = 0;
    end

    [ XJ, S ] = jcalc( model.jtype{i}, q(i) );
    vJ = S*qd(i);
    vJ_aux = S*qd_aux(i);
    Xup = XJ * model.Xtree{i};

    if model.parent(i) == 0
        v = vJ;
        v_aux = vJ_aux;
        a = Xup*(-a_grav) + S*qdd(i);
    else
        v = Xup*v_model_parent + vJ;
        v_aux = Xup*v_aux_model_parent + vJ_aux;
        a = Xup*a_model_parent + S*qdd(i) + crm(v_aux)*vJ;
    end
    f = model.I{i}*a + crf(v_aux)*model.I{i}*v;

    v = subs(v, cos(q), cosq);
    v = subs(v, sin(q), sinq);
    v_aux = subs(v_aux, cos(q), cosq);
    v_aux = subs(v_aux, sin(q), sinq);
    a = subs(a, cos(q), cosq);
    a = subs(a, sin(q), sinq);
    Xup = subs(Xup, cos(q), cosq);
    Xup = subs(Xup, sin(q), sinq);
    f = subs(f, cos(q), cosq);
    f = subs(f, sin(q), sinq);

    v_sym{i} = v;
    v_aux_sym{i} = v_aux;
    a_sym{i} = a;
    Xup_sym{i} = Xup;
    f_sym{i} = f;
    
    v_expr{i} = sym2codestr(v);
    v_aux_expr{i} = sym2codestr(v_aux);
    a_expr{i} = sym2codestr(a);
    Xup_expr{i} = sym2codestr(Xup);
    f_expr{i} = sym2codestr(f);

    v_expr{i} = processRawExpr(v_expr{i}, 'matlab', '', ['v', num2str(i), '_'], 'symbolic_raw', false, [6,1]);
    v_aux_expr{i} = processRawExpr(v_aux_expr{i}, 'matlab', '', ['v_aux', num2str(i), '_'], 'symbolic_raw', false, [6,1]);
    a_expr{i} = processRawExpr(a_expr{i}, 'matlab', '', ['a', num2str(i), '_'], 'symbolic_raw', false, [6,1]);
    Xup_expr{i} = processRawExpr(Xup_expr{i}, 'matlab', '', ['Xup', num2str(i), '_'], 'symbolic_raw', false, [6,6]);
    f_expr{i} = processRawExpr(f_expr{i}, 'matlab', '', ['f', num2str(i), '_'], 'symbolic_raw', false, [6,1]);
end

% % optimize for sin and cos
% for i = 1:model.NB
%     v_expr{i} = strrep(v_expr{i}, ['cos(q', num2str(i), ')'], ['cosq', num2str(i)]);
%     v_expr{i} = strrep(v_expr{i}, ['sin(q', num2str(i), ')'], ['sinq', num2str(i)]);
% 
%     v_aux_expr{i} = strrep(v_aux_expr{i}, ['cos(q', num2str(i), ')'], ['cosq', num2str(i)]);
%     v_aux_expr{i} = strrep(v_aux_expr{i}, ['sin(q', num2str(i), ')'], ['sinq', num2str(i)]);
% 
%     a_expr{i} = strrep(a_expr{i}, ['cos(q', num2str(i), ')'], ['cosq', num2str(i)]);
%     a_expr{i} = strrep(a_expr{i}, ['sin(q', num2str(i), ')'], ['sinq', num2str(i)]);
% 
%     Xup_expr{i} = strrep(Xup_expr{i}, ['cos(q', num2str(i), ')'], ['cosq', num2str(i)]);
%     Xup_expr{i} = strrep(Xup_expr{i}, ['sin(q', num2str(i), ')'], ['sinq', num2str(i)]);
% 
%     f_expr{i} = strrep(f_expr{i}, ['cos(q', num2str(i), ')'], ['cosq', num2str(i)]);
%     f_expr{i} = strrep(f_expr{i}, ['sin(q', num2str(i), ')'], ['sinq', num2str(i)]);
% end

%% backward loop
f_model_parent_expr = cell(1, model.NB);
tau_expr = cell(1, model.NB);

for i = model.NB:-1:1
    f_model_parent = sym(['f', num2str(model.parent(i)), '_'], [6,1], 'real');
    f = sym(['f', num2str(i), '_'], [6,1], 'real');

    [ ~, S ] = jcalc( model.jtype{i}, q(i) );
    tau = S' * f;

    if model.parent(i) ~= 0
        f_model_parent = f_model_parent + Xup_sym{i}'*f;

        f_model_parent_expr{i} = sym2codestr(f_model_parent);

        f_model_parent_expr{i} = processRawExpr(f_model_parent_expr{i}, 'matlab', '', ['f', num2str(model.parent(i)), '_'], 'symbolic_raw', false, [6,1]);
    end

    % do not use this if symbolic expression is too simple!
%     tau_expr{i} = sym2codestr(tau);

    tau_expr{i} = processRawExpr({['  A0[0][0] = ', char(tau), ';']}, 'matlab', '', ['tau', num2str(i), '_'], 'symbolic_raw', false, [1,1]);
end

%% output to file
fid = fopen(filename, 'w');

fprintf(fid, 'function [tau, f] = %s(q, qd, qd_aux, qdd)\n\n', filename(1:end-2));

% handle input first
for i = 1:model.NB
    fprintf(fid, 'cosq%d = cos(q(%d));\n', i, i);
    fprintf(fid, 'sinq%d = sin(q(%d));\n', i, i);
    fprintf(fid, 'qd%d = qd(%d);\n', i, i);
    fprintf(fid, 'qd_aux%d = qd_aux(%d);\n', i, i);
    fprintf(fid, 'qdd%d = qdd(%d);\n', i, i);
end
fprintf(fid, '\n');

% output to file
for i = 1:model.NB
    fprintf(fid, '%s\n', v_expr{i});
    fprintf(fid, '%s\n', v_aux_expr{i});
    fprintf(fid, '%s\n', a_expr{i});
    fprintf(fid, '%s\n', Xup_expr{i});
    fprintf(fid, '%s\n', f_expr{i});
end

for i = model.NB:-1:1
    fprintf(fid, '%s\n', tau_expr{i});
    fprintf(fid, '%s\n', f_model_parent_expr{i});
end

% handle output
fprintf(fid, 'tau = zeros(%d, 1);\n', model.NB);
for i = 1:model.NB
    fprintf(fid, 'tau(%d) = tau%d_1;\n', i, i);
end
fprintf(fid, '\n');

fprintf(fid, 'f = zeros(6, %d);\n', model.NB);
for i = 1:model.NB
    for j = 1:6
        fprintf(fid, 'f(%d, %d) = f%d_%d;\n', j, i, i, j);
    end
end
fprintf(fid, '\n');

fclose(fid);



