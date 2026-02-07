% this is for the end effector
function x_ee = fk_double_pendulum(q1, q2, l)
    p1= [l*cos(q1), l*sin(q2)];
    p2 = p1 + [l*cos(q1+q2), l*sin(q1+q2)];
    x_ee = p2;
end 