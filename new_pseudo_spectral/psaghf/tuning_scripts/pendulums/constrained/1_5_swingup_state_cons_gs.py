'''
For the 1 - 5 link pendulum we grid search over:
    (s_max, abs_tol, rel_tol, k, p: degree of the poly, k_cons, c_cons, )
with square state constraints
    x_max_lower
    x_max_upper
And report the performance on the forward simulation

Results are stored in the folder storage.
'''