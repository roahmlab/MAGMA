function [part_k, part_inv, part_free] = get_linear_coefficient_cheat(expr, w)
    % The goal was 
    % expr = part_k * w + 1/w * part_inv + part_free
    % but this was too computationally intensive for complicated
    % expressions. Thus, our `part_k` might have terms of k
    % However, this turns out not to be a problem for the AGHF problem
    % We showed this for the general case analytically by hand.

    % This fails when the symbolic expression is too complicated and has
    % terms of the form 1/w.
    % expr: a symbolic vector
    % w: a symbolic variable
    part_k = jacobian(expr, w);
    fprintf("a1\n");
    
    syms inv_w
    expr_inv = subs(expr, 1/w, inv_w);
    part_inv = jacobian(expr_inv, inv_w);
    fprintf("a2\n");

    part_extra = part_k * w + part_inv * (1/w);
    part_free = expr - part_extra;
    
    % part_k = simplify(part_k, 'Steps', 100);
    % part_inv = simplify(part_inv, 'Steps', 100);
    % part_free = simplify(expand(part_free), 'Steps', 100);

    % part_k = simplify(part_k); % UNCOMMENT THIS?

    fprintf("a3\n");
end