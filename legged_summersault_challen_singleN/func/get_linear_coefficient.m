function [part_k, part_inv, part_free] = get_linear_coefficient(expr, w)
    % This fails when the symbolic expression is too complicated and has
    % terms of the form 1/w.
    % expr: a symbolic vector
    % w: a symbolic variable
    part_k = jacobian(expr, w);
    
    syms inv_w
    expr_inv = subs(expr, 1/w, inv_w);
    part_inv = jacobian(expr_inv, inv_w);

    part_extra = part_k * w + part_inv * (1/w);
    part_free = expr - part_extra;
    
    part_k = simplify(part_k, 'Steps', 100);
    part_inv = simplify(part_inv, 'Steps', 100);
    part_free = simplify(expand(part_free), 'Steps', 100);
    
    % make sure things went as planned: i.e, all the parts
    % do not have w. If this goes wrong then w is not linear or 1/w
    if any(has(part_k, w))
        error('Error: The variable %s is present in the part_k.', char(w));
    end

    if any(has(part_inv, w))
        error('Error: The variable %s is present in the part_inv.', char(w));
    end

    if any(has(part_free, w))
        error('Error: The variable %s is present in the part_free.', char(w));
    end    

end