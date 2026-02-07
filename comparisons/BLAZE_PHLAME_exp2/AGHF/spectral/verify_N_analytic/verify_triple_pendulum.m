q1 = rand(1);
q2 = rand(1);
q3 = rand(1);
qd1 = rand(1);
qd2 = rand(1);
qd3 = rand(1);
qdd1 = rand(1);
qdd2 = rand(1);
qdd3 = rand(1);
qddd1 = rand(1);
qddd2 = rand(1);
qddd3 = rand(1);

N_sym = N_func_symbolic_3p(q1, q2, q3, qd1, qd2, qd3, qdd1, qdd2, qdd3, qddd1, qddd2, qddd3);
N_ana = N_func_3p(q1, q2, q3, qd1, qd2, qd3, qdd1, qdd2, qdd3, qddd1, qddd2, qddd3);

norm(N_sym-N_ana)