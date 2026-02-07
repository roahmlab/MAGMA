function make_video_4view(fp_urdf, q_traj, obs_mat_values, figure_width, figure_height, xlim_v, ylim_v, zlim_v, mesh_flag, fp_video, ...
    add_labels)
% Renders a video from q_traj and stores it in fp_video
% Inputs:
% ----------
% mesh_flag: 'on' or 'off'

[n_samples, N] = size( q_traj );

robot = importrobot(fp_urdf);
config_standing = homeConfiguration(robot);

% get frame names
frame_names = cell(1, N);
for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

video = VideoWriter(fp_video);
video.FrameRate = 30;
video.Quality = 100;
open(video);
for ii = 1 : n_samples
    fprintf("%d / %d \n", ii, n_samples);
    multi_plot_config( robot, mesh_flag, q_traj(ii, :), xlim_v, ylim_v, zlim_v, obs_mat_values, add_labels, figure_width, figure_height, false);
    frame = getframe(gcf);
    frame.cdata = imresize(frame.cdata, [figure_height, figure_width]);
    writeVideo(video, frame);
    close(gcf);
end

close(video);


end