function h = draw_sphere(center, radius) 

    % theta = linspace(0, 2*pi, 30);
    % phi = linspace(0, pi, 20);
    
    % lower quality sphere
    theta = linspace(0, 2*pi, 10);
    phi = linspace(0, pi, 10);    
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', 0.3, 'EdgeAlpha', 0.01);
end