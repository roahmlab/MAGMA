function make_video_hq_1view(fp_urdf, q_traj, obs_mat_values, figure_width, figure_height, xlim_v, ylim_v, zlim_v, fp_video, show_figure, view_val)

[n_samples, N] = size( q_traj );

robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
% config_standing = homeConfiguration(robot);

% get frame names
% frame_names = cell(1, N);
% for ii = 1: N
%     frame_names{ii} = config_standing(ii).JointName;
% end

video = VideoWriter(fp_video);
video.FrameRate = 30;
video.Quality = 100;
open(video);

for ii = 1 : n_samples
    fprintf("%d / %d \n", ii, n_samples);
    single_show_config( robot, q_traj(ii, :).', xlim_v, ylim_v, zlim_v, obs_mat_values, figure_width, figure_height, show_figure, view_val);
    frame = getframe(gcf);
    % frame.cdata = imresize(frame.cdata, [figure_height, figure_width]);
    writeVideo(video, frame);
    close(gcf);
end

close(video);

end