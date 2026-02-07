clear; clc;

%% initialization
model = create_model_from_urdf('fetch.urdf');

% temporarily ignore these properties
if isfield(model, 'friction')
    model = rmfield(model, 'friction');
end
if isfield(model, 'damping')
    model = rmfield(model, 'damping');
end
if isfield(model, 'transmissionInertia')
    model = rmfield(model, 'transmissionInertia');
end

% allocate symbolic variables
q = sym('q',[model.NB,1],'real');
qd = sym('qd',[model.NB,1],'real');
qda = sym('qda',[model.NB,1],'real');
qdd = sym('qdd',[model.NB,1],'real');

% replace inertial parameters with symbolic variables as well
mass = sym('m', [model.NB,1], 'real');
com = sym('c', [model.NB,3], 'real');
I = sym('I', [model.NB,6], 'real');

for i = 1:model.NB
    model.I{i} = mcI(mass(i), ...
                     com(i,:)', ...
                     [I(i,1),I(i,2),I(i,3); ...
                      I(i,2),I(i,4),I(i,5); ...
                      I(i,3),I(i,5),I(i,6)]);
end

% compute inverse dynamics (passivity-based)
tau = ID_passive( model, q, qd, qda, qdd );

% declare nominal dynamic parameters
theta = [mass; reshape(com, [], 1); reshape(I, [], 1)];

%% decompose symbolic inverse dynamics results, find the ultimate nominal dynamic parameters
vas = [];
for i = 1:model.NB
    [co, va] = coeffs(tau(i), theta);
    vas = [vas, va];
end

%% clean up the parameters and make sure there's no repeated variables
vas_clean = [];
isrepeat = false(1, length(vas));
for i = 1:length(vas)
    if ~isrepeat(i)
        vas_clean = [vas_clean, vas(i)];
        for j = (i+1):length(vas)
            if isequal(vas(i), vas(j))
                isrepeat(j) = true;
            end
        end
    end
end

%% declare new dynamic parameter and replace in inverse dynamics
theta = sym('th', [length(vas_clean), 1], 'real');

tau = expand(tau);
tau = subs(tau, vas_clean', theta);

%% decompose again with the new dynamic parameters
Y = sym(zeros(model.NB, length(theta)));

for i = 1:model.NB
    [co, va] = coeffs(tau(i), theta);
    for j = 1:length(va)
        varch = char(va(j));
        Y(i, str2double(varch(3:end))) = co(j);
    end
end

%% export everything to matlab functions
theta = vas_clean;

% matlabFunction(theta, 'Vars', {mass, com, I}, 'File', 'kinova_theta.m');
% matlabFunction(Y, 'Vars', {q, qd, qda, qdd}, 'File', 'kinova_Y.m');


