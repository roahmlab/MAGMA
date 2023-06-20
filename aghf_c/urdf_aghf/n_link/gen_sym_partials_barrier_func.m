close all; clc; clear;
%% forward kinematics
FP_BASE = "/home/cesarramos/repos/AGHF";
urdf_fp = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v6.urdf"; 
model = create_model_from_urdf(urdf_fp);
n = 2;
q = sym('q', [n, 1], 'real');

% q = [0.0; 0.0];
% q = [pi/2; 0.0];
% q = [-pi/2; 0];

% spatialForwardKinematics(model, q, 3, 0, [eye(3), [0.2500;0;0]; 0 0 0 1])n
[R, p, dR, dp, ddR, ddp] = spatialForwardKinematics(model, q, n, 0);
%%
ci = sym('ci', [3, 1], 'real');
% xee = sym('xee', [3, 1], 'real');
syms Ri ri real

% bfv = simple_bf(p, mat_ci, vec_Ri, vec_ri)
[bf_comp, bf_comp_sq]  = get_bf_component(p, ci, Ri, ri);
bf_comp_sq = simplify(bf_comp_sq);

%% second version
pbf_comp_pq = jacobian(bf_comp, q);
pbf_comp_pq = simplify(pbf_comp_pq);

p1 = 4 * (min(0, bf_comp))^2;
p2 = piecewise(bf_comp> 0, 0, bf_comp<0, pbf_comp_pq);
bf_term = p1 * p2;


%%
% function pb_py(pbf_comp_pq,)
% 
% end

function [bf_comp, bf_comp_sq] = get_bf_component(pos_ef, ci, Ri, ri)
        dif = (norm(pos_ef - ci, 2));
        dif_sq = dif ^ 2;
        num = dif_sq - Ri ^2;
        den = dif_sq - ri ^ 2;
        rhs = num / den;
        bf_comp_sq = rhs ^ 2;
        bf_comp = rhs;
end