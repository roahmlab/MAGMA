import os
import pybullet as p
import pybullet_data
import scipy.io
import numpy as np
import cv2
import ipdb


def load_robot(fp_urdf):
    """Load the robot URDF and return its ID."""
    return p.loadURDF(fp_urdf, useFixedBase=True)

def create_obstacles(obs_mat_values):
    """Create obstacles in the simulation based on the provided positions and sizes."""
    for i in range(obs_mat_values.shape[1]):
        pos = obs_mat_values[:3, i]
        size = obs_mat_values[3, i]
        collision_shape = p.createCollisionShape(p.GEOM_SPHERE)
        visual_shape = p.createVisualShape(p.GEOM_SPHERE, radius=size, rgbaColor=[1, 0, 0, 1])
        p.createMultiBody(baseMass=0, baseCollisionShapeIndex=collision_shape, 
                          baseVisualShapeIndex=visual_shape, basePosition=pos)

def setup_camera(view_type):
    """Setup and return view and projection matrices for different camera views."""
    if view_type == "top":
        view_matrix = p.computeViewMatrix([0, 0, 4], [0, 0, 0], [1, 0, 0])
    elif view_type == "side":
        view_matrix = p.computeViewMatrix([4, 0, 0], [0, 0, 0], [0, 0, 1])
    elif view_type == "front":
        view_matrix = p.computeViewMatrix([0, -4, 0], [0, 0, 0], [0, 0, 1])
    else:  # isometric
        view_matrix = p.computeViewMatrixFromYawPitchRoll([0, 0, 0], 3, 45, -35, 0, 2)
    
    proj_matrix = p.computeProjectionMatrixFOV(60, 1.0, 0.1, 100)
    return view_matrix, proj_matrix

def capture_frame(view_matrix, proj_matrix, width, height):
    """Capture a frame from the simulation and return it as a BGR image."""
    img_arr = p.getCameraImage(width, height, view_matrix, proj_matrix)
    frame = np.reshape(img_arr[2], (height, width, 4))[:, :, :3]
    return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

def make_video_robot(fp_urdf, fp_mat, fp_video, t_total, video_params):
    """
    Generates a video of the robot following the trajectory defined by fp_mat with multiple views.
    
    fp_urdf: str: absolute path of the urdf, assumed that meshes are in a folder named 'meshes'.
    fp_mat: str: absolute path to a .mat file that contains obs_mat_values, q_traj.
    fp_video: str: Path where the video will be stored.
    t_total: float: Total time of the trajectory in seconds.
    video_params: dict: Video parameters including frame width, height, and fourcc codec.
    """

    data = scipy.io.loadmat(fp_mat)
    q_traj = data['q_traj'].T
    obs_mat_values = data['obs_mat_values']

    n_t, NB = q_traj.shape
    # ipdb.set_trace()
    fps = n_t / t_total

    client = p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)

    robot_id = load_robot(fp_urdf)
    create_obstacles(obs_mat_values)

    frame_width, frame_height = video_params['width'], video_params['height']
    video_writer = cv2.VideoWriter(fp_video, video_params['fourcc'], fps, (frame_width * 2, frame_height * 2))

    view_types = ["top", "side", "front", "isometric"]
    
    p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 1)
    p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 1)
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)

    for step in range(n_t):
        q = q_traj[step, :]

        for joint in range(NB):
            p.resetJointState(robot_id, joint, q[joint])

        p.stepSimulation()

        frames = []
        for view_type in view_types:
            view_matrix, proj_matrix = setup_camera(view_type)
            frame = capture_frame(view_matrix, proj_matrix, frame_width, frame_height)
            frames.append(frame)

        # Combine frames into a 2x2 grid
        top_row = np.hstack((frames[0], frames[1]))
        bottom_row = np.hstack((frames[2], frames[3]))
        combined_frame = np.vstack((top_row, bottom_row))

        video_writer.write(combined_frame)

    video_writer.release()
    p.disconnect()

# Example Usage
fp_urdf = "../../AGHF_comparisons/urdfs/kinova-gen3/kinova_mod.urdf"
fp_mat = "../test_scripts/kinova/temp_storage/kinova_test_hard.mat"
# fp_mat = "../../AGHF_comparisons/kinova_hard_obstacles/test_hard.mat"


fp_video = "test.mp4"
t_total = 2.0  # 2 seconds total simulation

# Camera parameters
cam_params = {
    'target': [0, 0, 0],
    'distance': 3,
    'yaw': 50,
    'pitch': -35,
    'fov': 60
}

# Video parameters
video_params = {
    'width': 1000,
    'height': 1000,
    'fourcc': cv2.VideoWriter_fourcc(*'mp4v')
}

make_video_robot(fp_urdf, fp_mat, fp_video, t_total, video_params)
