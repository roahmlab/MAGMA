% this is for the end effector
function x_ee = fk_triple_pendulum(q1, q2, q3, l)
    p1= [l*cos(q1), l*sin(q2)];
    p2 = p1 + [l*cos(q1+q2), l*sin(q1+q2)];
    p3 = p2 + [l*cos(q1 + q2 + q3), l*sin( q1 + q2 + q3)];
    x_ee = p3;
end 