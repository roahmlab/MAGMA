x = linspace(0, 1, 100);  % Create 100 points between 0 and 1
xmax = 0.8;
xmax_line = [0.8, 0.8;
             -10, 4000];
cons_line = [0, 1;
             0, 0];
g = x - xmax;
c = 20;
kcons = 1E5;
S = 0.5 + 0.5*tanh(c*g);
aghf_cons = kcons .* (g.^2) .* S;

figure;  % Create a new figure
video_filename = 'line_animation.mp4';  % Name of the video file
v = VideoWriter(video_filename, 'Motion JPEG AVI');  % Create a video writer object
v.FrameRate = 20;  % Set the frame rate
open(v);  % Open the video file

for i = 1:length(x)
    subplot(3,1,1)
    plot(xmax_line(1,:), xmax_line(2,:), 'r--', 'LineWidth', 2);
    hold on
    plot(cons_line(1,:), cons_line(2,:), 'k--', 'LineWidth', 2);
    hold on
    plot(x(1:i), g(1:i), 'b', 'LineWidth', 2);  % Plot incrementally
    legend('x_{max}','g(x) = 0', 'g(x)')
    axis([0 1 -1.2 0.5]);  % Set axis limits
    ylabel('g(x)')
    grid on;
    drawnow;  % Update the figure

    subplot(3,1,2)
    plot(xmax_line(1,:), xmax_line(2,:), 'r--', 'LineWidth', 2);
    hold on;
    plot(x(1:i), S(1:i), 'k', 'LineWidth', 2);  % Plot incrementally
    axis([0 1 0 1]);  % Set axis limits
    grid on;
    legend('x_{max}','S(g(x))')
    ylabel('S(g(x))')
    drawnow;  % Update the figure

    subplot(3,1,3)
    plot(xmax_line(1,:), xmax_line(2,:), 'r--', 'LineWidth', 2);
    hold on;
    plot(x(1:i), aghf_cons(1:i), 'g', 'LineWidth', 2);  % Plot incrementally
    axis([0 1 0 4000]);  % Set axis limits
    legend('x_{max}','AGHF Penalty')
    xlabel('x')
    ylabel('AGHF Penalty')
    grid on;
    drawnow;  % Update the figure
    
    screenposition = [ 20.7292, 0, 12.0104, 12.0104];
    set(gcf,'Units','inches');
    set(gcf,...
    'Position',screenposition,...
    'PaperSize',screenposition(3:4)); %configure the print paper size to fit the figure size

    % Capture the plot as a frame
    frame = getframe(gcf);
    writeVideo(v, frame);  % Write the frame to the video
end

close(v);  % Close the video file