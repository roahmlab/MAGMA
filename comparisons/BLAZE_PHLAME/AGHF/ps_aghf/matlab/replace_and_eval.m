function value = replace_and_eval(symbolic_values, numeric_values, sym_expr)
    value = sym_expr;
    for ii = 1 : numel(symbolic_values)
        value = subs( value, symbolic_values{ii}, numeric_values{ii});
    end
    value = double(value);
end