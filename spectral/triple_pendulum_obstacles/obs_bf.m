function res = obs_bf(q, c, r, R, l)
    % x = [q; qd]
    % c: position of the obstacle
    % r: actual radius of the obstacle
    % R: radius of influence of the obstacle
    x_ee = fk_triple_pendulum(q(1), q(2), q(3), l).';
    % f_num = (x_ee - c).' * (x_ee - c) - R^2;
    % f_den = (x_ee - c).' * (x_ee - c) - r^2;
    % f = f_num / f_den;
    % res = 1 + 0.5 * (f - abs(f)) ^ 2;
    f = log( (x_ee - c).' * (x_ee - c) - r^2 );
    res = 1 +  ( 0.5 * (f - abs(f)) ) ^ 2;    
end