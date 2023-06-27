
%% forward kinematics
close all; clc; clear;
% inputs
% ------
FP_BASE = "/home/cesarramos/repos/AGHF";
urdf_fp = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v6.urdf"; 
model = create_model_from_urdf(urdf_fp);
n = 2;
q = sym('q', [n + 1, 1], 'real'); % + 1 for a hack in spatialForwardKinematics

q_val = [0 0 0]; % last angle is for the dummy joint
[~, p, ~, ~, ~, ~] = spatialForwardKinematics(model, q_val, 3, 0);
p
% [~, p, ~, ~, ~, ~] = spatialForwardKinematics(model, q, 3, 0);
%%
% body
% -----
[R, p, dR, dp, ddR, ddp] = spatialForwardKinematics(model, q, n+1, 0); % n+1 is a hack to introduce a dummy end effector
ci = sym('ci', [3, 1], 'real');
syms Ri ri real

bf_comp = get_bf_component(p, ci, Ri, ri);
bf_comp = simplify(bf_comp);

pbf_comp_pq = jacobian(bf_comp, q);
pbf_comp_pq = simplify(pbf_comp_pq);

p1 = 4 * (min(0, bf_comp))^2;
% p2 = piecewise(bf_comp> 0, 0, bf_comp<0, pbf_comp_pq);
% bf_term = simplify(p1 * p2);

matlabFunction(pbf_comp_pq, "Vars", {Ri, ri, ci, q}, "File", "draft/get_pbf_comp_pq");
matlabFunction(p1, "Vars", {Ri, ri, ci, q}, "File", "draft/get_p1_bf_term");
matlabFunction(bf_comp, "Vars", {Ri, ri, ci, q}, "File", "draft/get_bf_comp");

%%
Ri_vec = [2];
ri_vec = [0.1];
% ci_mat = [0, -1; 0, 0; 1, 1];
ci_mat = [-2; 
           0; 
           1];
q_val = [0.0; 0.0; 0.0];
bf = get_barrier_function(Ri_vec, ri_vec, ci_mat, q_val)
simple_bf([-2;0;0], ci_mat, Ri_vec, ri_vec)

%% now make sure the gradient is correct using finite differences

%%
function pbf_py = get_pbf_py(pbf_comp_pq)
    
end

function bf = get_barrier_function(Ri_vec, ri_vec, ci_mat, q)
    n_obstacles = size(Ri_vec, 1);
    bf = 1.0;

    for ii = 1 : n_obstacles
        Ri = Ri_vec(ii);
        ri = ri_vec(ii);
        ci = ci_mat(:, ii);
        bf_comp = get_bf_comp(Ri, ri, ci, q);
        bf = bf + (min(0, bf_comp))^2;
    end
end

function bf_term = get_bf_term(Ri, ri, ci, q)
    % doens't requires the position of the end effector because that
    % mapping is already incorporated in the symbolic expressions.
    bf_comp = get_bf_comp(Ri, ri, ci, q);
    if bf_comp > 0
        bf_term = 0;
    else
        pbf_comp_pq = get_pbf_comp_pq(Ri, ri, ci, q);
        p1 = get_p1_bf_term(Ri, ri, ci, q);
        bf_term = p1 * pbf_comp_pq;
    end
end

function bf_comp = get_bf_component(pos_ef, ci, Ri, ri)
        dif = (norm(pos_ef - ci, 2));
        dif_sq = dif ^ 2;
        num = dif_sq - Ri ^2;
        den = dif_sq - ri ^ 2;
        rhs = num / den;
        bf_comp = rhs;
end