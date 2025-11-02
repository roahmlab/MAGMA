function cout = aghf_unicycle(s, total_constraints, aps_and_u, D, D2, k, ...
    k_cons_input, k_cons_state, k_cons_obs, c_cons, x0, xf, p, ...
    NB, rhs_fun, rhs_fun_P, scaling, x_cmin, x_cmax, s_max_alm)

%% === Unpack state, duals ===
% For unicycle: state is just [x, y, θ], so dimension is NB (not 2*NB)
n_state = (p-1) * NB;  % CHANGED: removed *2
n_dual = (p-1) * total_constraints;

aps = aps_and_u(1:n_state);
u_all = aps_and_u(n_state + 1:n_state + n_dual);

% Reshape: each row is one interior node, each column is a state component
aps_helper = reshape(aps, p-1, NB);  % CHANGED: removed *2
x = [xf'; aps_helper; x0'];  % Now this will work: [(p+1) × NB]

dx = D * x;
ddx = D2 * x;

if total_constraints > 0
    u_matrix = reshape(u_all, p-1, total_constraints);
else
    u_matrix = [];
end

%% === Evaluate AGHF RHS ===
ds = zeros(p+1, NB);  % CHANGED: removed *2
du_ds = zeros(p+1, total_constraints);

rhs_x_norms = zeros(p+1, 1);
rhs_mu_norms = zeros(p+1, 1);

for i = 1:p+1
    x_i = x(i, :)';
    dx_i = dx(i, :)';
    ddx_i = ddx(i, :)';
    
    if i == 1 || i == p+1 || total_constraints == 0
        u_i = zeros(total_constraints, 1);
    else
        u_i = u_matrix(i-1, :)';
    end
    
    rhs = rhs_fun(x_i, dx_i, ddx_i, u_i, k, scaling, ...
                  k_cons_input, k_cons_state, k_cons_obs, c_cons);

    % Split out components
    rhs_x = rhs(1:NB);  % CHANGED: removed *2
    if total_constraints > 0
        rhs_mu = rhs(NB + 1:end);  % CHANGED: removed *2
    else
        rhs_mu = [];
    end
    
    rhs_x_norms(i) = norm(rhs_x);
    if ~isempty(rhs_mu)
        rhs_mu_norms(i) = norm(rhs_mu);
    end
    
    ds(i, :) = rhs_x';
    if ~isempty(rhs_mu)
        du_ds(i, :) = rhs_mu';
    end
end

% Remove boundary conditions (first and last nodes)
ds_interior = ds(2:end-1, :);
du_ds_interior = du_ds(2:end-1, :);
cout = [ds_interior(:); du_ds_interior(:)];

%% === Diagnostics ===
persistent call_count
if isempty(call_count)
    call_count = 0;
end
call_count = call_count + 1;

persistent rhs_diagnostics
if isempty(rhs_diagnostics)
    rhs_diagnostics = struct('s', [], 'rhs_x_norms', [], 'rhs_mu_norms', []);
end

% Store every 10th call
if mod(call_count, 10) == 0
    rhs_diagnostics.s(end+1) = s;
    rhs_diagnostics.rhs_x_norms(:, end+1) = rhs_x_norms;
    rhs_diagnostics.rhs_mu_norms(:, end+1) = rhs_mu_norms;
end

% Export to base workspace when near end of integration
if s > s_max_alm * 0.99
    assignin('base', 'rhs_diagnostics', rhs_diagnostics);
end

end