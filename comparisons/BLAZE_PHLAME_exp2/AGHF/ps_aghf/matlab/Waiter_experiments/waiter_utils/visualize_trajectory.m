%%
function visualize_trajectory(q_traj,fp_urdf,t_total,fp_video)
    %% paths
    addpath("../plotting/")
    
    %% Parameters
    create_pdf = false;
    
    %% Load the robot and trajectory
    
    robot = importrobot(fp_urdf, "DataFormat", "col");
   
    %% Make video
    sc_digit = {[-1.3, 1.3], [-1, 1.1], [-0.3, 2.4]};
    show_floor = false;
    x_lim = sc_digit{1};
    y_lim = sc_digit{2};
    z_lim = sc_digit{3};
    
    az_el = [7, 12];
    width_video = 2000;
    height_video = 2000;
    solver_method = "aghf";
    visual_obstacle = [];
    fp_fwd_mat = [];
    data = [];
    
    make_video_website(fp_urdf, fp_fwd_mat, fp_video, solver_method, show_floor, ...
        width_video, height_video, t_total, x_lim, y_lim, z_lim, az_el, visual_obstacle, q_traj);
end
    
    
    
    
    
    
    
    
    
    
    
    
    
    

