from blender_tools import BlenderTools
from urchin import URDF
from scipy.io import loadmat
import numpy as np
from collections import namedtuple
import trimesh
import os
import sys
import pdb


Scenario = namedtuple("Scenario", "t q_traj q_traj_ini obs_mat q_start q_goal, q_traj_fwd")

def load_blender_scenario(fp_mat):
    """
    Loads a .mat file formatted to be used in Blender.

    The .mat file should contain the following variables:
    - q_traj: Forward trajectory matrix of shape (num_times, nq).
    - q_traj_ini: Initial guess trajectory matrix of shape (num_times, nq).
    - t: Time vector of shape (num_times, 1).
    - obs_mat: Obstacle matrix of shape (num_obs, 4), where each row is [x, y, z, radius].
    - q_start: Starting configuration of shape (1, nq).
    - q_goal: Goal configuration of shape (1, nq).

    Args:
        - fp_mat (str): File path to the .mat file containing the scenario.

    Returns:
        - t (np.ndarray): Time vector of shape (num_times, 1).
        - q_traj (np.ndarray): Forward trajectory matrix of shape (num_times, nq).
        - q_traj_ini (np.ndarray): Initial guess trajectory matrix of shape (num_times, nq).
        - obs_mat (np.ndarray): Obstacle matrix of shape (num_obs, 4).
        - q_start (np.ndarray): Starting configuration of shape (nq, 1).
        - q_goal (np.ndarray): Goal configuration of shape (nq, 1).
    """
    data_scenario = loadmat(fp_mat)
    q_traj = data_scenario['q_traj_sol']
    q_traj_fwd = data_scenario['q_traj_fwd']
    q_traj_ini = data_scenario['q_traj_ini_guess']
    t = data_scenario['solution_t']
    obs_mat = data_scenario['obs_mat']
    q_start = data_scenario['q_start']
    q_goal = data_scenario['q_goal']
    
    return Scenario(t, q_traj, q_traj_ini, obs_mat, q_start, q_goal, q_traj_fwd)


def interpolate_wraparound_q(q, in_time, out_time):
    in_time = np.squeeze(in_time)
    out_time = np.squeeze(out_time)
    q_interpolated = [None]*q.shape[1]
    wrapped_q = (q + np.pi) % (2 * np.pi)
    # import pdb; pdb.set_trace()
    for i in range(q.shape[1]):
        q_interpolated[i] = np.interp(out_time, in_time, wrapped_q[:,i], period=2*np.pi)
        
    q_interpolated = np.array(q_interpolated, order='F').T # Use fortran order so it's C order when transposed.
    q_interpolated = q_interpolated - np.pi
    return q_interpolated


def add_robot_trajectory(blender, time_array, trajectory_array, speed = 1.0, base_name = "Robot", material = None, use_trimesh_material = False):
    fps = blender.fps
    start_time = np.min(time_array)
    final_time = np.max(time_array)
    blender_time = start_time / speed
    start_step = int(blender_time * fps) + 1
    blender_start_time = start_step / fps
    blender_time = final_time / speed
    final_step = int(blender_time * fps)
    blender_stop_time = final_step / fps
    num_steps = final_step - start_step
    blender_time_array = np.linspace(blender_start_time, blender_stop_time, num_steps+1)

    # Interpolate to match the desired fps and speed
    q_traj = interpolate_wraparound_q(trajectory_array, time_array, blender_time_array)
    fk = robot.visual_trimesh_fk_batch(q_traj)

    # Get the collection
    robot_collection = blender.create_find_collection(f'{base_name}Collection')

    # Create the robot and trajectory in blender
    for link_i, mesh in enumerate(fk):
        try:
            obj = blender.get_unmanaged_name(f'{base_name}_{link_i}')
        except ValueError:
            if material is not None:
                mat = material
            else:
                try:
                    if use_trimesh_material:
                        mat = blender.find_material(f"{base_name}Material_{link_i}")
                    else:
                        mat = blender.find_material(f"{base_name}Material")
                except ValueError:
                    if use_trimesh_material:
                        if isinstance(mesh.visual, trimesh.visual.color.ColorVisuals):
                            color = mesh.visual.main_color.astype(float)/255
                        elif isinstance(mesh.visual, trimesh.visual.texture.TextureVisuals):
                            color_visual = mesh.visual.to_color()
                            color = color_visual.main_color.astype(float)/255
                        else:
                            color = (0.8, 0.8, 0.8, 1.0)
                        mat = blender.create_material(
                            f"{base_name}Material_{link_i}",
                            color=color,
                        )
                    else:
                        mat = blender.create_material(f"{base_name}Material")
            obj = blender.add_mesh(
                mesh,
                material=mat,
                collection=robot_collection,
                name=f'{base_name}_{link_i}',
                )
        for time_i, pose in enumerate(fk[mesh]):
            blender.keyframe_pose(obj, pose, time_i + start_step)
    return final_step


def add_waypoint(blender, start_time, end_time, waypoint, base_name = "Waypoint", material = None):
    fps = blender.fps
    start_step = int(start_time * fps) + 1
    end_step = int(end_time * fps) + 1

    # Get the collection
    waypoint_collection = blender.create_find_collection(f'{base_name}Collection')
    
    fk = robot.visual_trimesh_fk(waypoint)

    for link_i, mesh in enumerate(fk):
        try:
            obj = blender.get_unmanaged_name(f'{base_name}_{link_i}')
        except ValueError:
            if material is not None:
                mat = material
            else:
                try:
                    mat = blender_tools.find_material(f"{base_name}Material")
                except ValueError:
                    mat = blender_tools.create_material(f"{base_name}Material")
            obj = blender.add_mesh(
                mesh,
                material=mat,
                collection=waypoint_collection,
                name=f'{base_name}_{link_i}',
                )
            blender.keyframe_show_hide(obj, 0, show=False)
        blender.keyframe_pose(obj, fk[mesh], start_step)
        blender.keyframe_pose(obj, fk[mesh], end_step - 1)
        blender.keyframe_show_hide(obj, start_step, show=True)
        blender.keyframe_show_hide(obj, end_step, show=False)


# time (num_times, 1)
# joint positions matching time (num_times, num_joints) 
# q_traj_ini is the initial trajectory guess (num_times, num_joints) 

base_dir = os.path.join(os.path.dirname(__file__), "..")
robot_path = os.path.join(base_dir,"urdfs/kinova_arm_blender/gen3.urdf")
# all_scenarios_path = os.path.join(base_dir,"blender_viz/blender_scenario_mat_files/RSS_experiment2_spheres")
# blend_file_outputpath = os.path.join(base_dir,"blender_viz/blender_viz_outputs/RSS_experiment2_spheres")

# all_scenarios_path = os.path.join(base_dir,"blender_viz/blender_scenario_mat_files/RSS_experiment2_sparrows")
# blend_file_outputpath = os.path.join(base_dir,"blender_viz/blender_viz_outputs/RSS_experiment2_sparrows")

# all_scenarios_path = os.path.join(base_dir,"blender_viz/blender_scenario_mat_files/RSS_experiment2_sparrows_overapp")
# blend_file_outputpath = os.path.join(base_dir,"blender_viz/blender_viz_outputs/RSS_experiment2_sparrows_overapp")

all_scenarios_path = os.path.join(base_dir,"blender_viz/blender_scenario_mat_files/RSS_experiment2_sparrows_overapp_final")
blend_file_outputpath = os.path.join(base_dir,"blender_viz/blender_viz_outputs/RSS_experiment2_sparrows_overapp_final")

# all_scenarios_path = os.path.join(base_dir,"blender_viz/blender_scenario_mat_files/RSS_experiment2_spheres_overapp")
# blend_file_outputpath = os.path.join(base_dir,"blender_viz/blender_viz_outputs/RSS_experiment2_spheres_overapp")

mat_files = [f for f in os.listdir(all_scenarios_path) if f.endswith('.mat')]

# import pdb; pdb.set_trace()
for mat_file in mat_files:
    # Construct the full path to the .mat file
    scenario_path = os.path.join(all_scenarios_path, mat_file) 
    
    # Extract the base name without the extension
    base_name, _ = os.path.splitext(mat_file)
    
    if not (base_name == "kinova_blender_sparrows_scene_004"):
        continue
    
    print(f"Base name: {base_name}")
    blend_filename = f"{base_name}.blend"
    
    # import pdb; pdb.set_trace()
    
    blend_filepath = os.path.join(blend_file_outputpath, blend_filename)
    
    blender_tools = BlenderTools()
    blender_tools.open_blender_file(blend_filepath)
    blender_tools.basic_init()

    robot = URDF.load(robot_path)
    scenario = load_blender_scenario(scenario_path)

    # interpolate to match the desired fps and speed
    fps = 120
    blender_tools.set_frame_info(render_fps=fps)
    final_step = add_robot_trajectory(blender_tools, scenario.t, scenario.q_traj, use_trimesh_material=True)
    mat = blender_tools.create_material("RobotGuessMaterial", color=(0.9569, 0.4039, 0.0, 1))
    add_robot_trajectory(blender_tools, scenario.t, scenario.q_traj_ini, base_name="RobotGuess")
    blender_tools.set_frame_info(final_frame = final_step)
    add_robot_trajectory(blender_tools, scenario.t, scenario.q_traj_fwd, base_name="RobotFwdSim")
    blender_tools.set_frame_info(final_frame = final_step)

    # Add the waypoints
    start_time = np.min(scenario.t)
    final_time = np.max(scenario.t)
    # start_material = blender_tools.create_material(
    #     "StartWaypointMaterial",
    #     color=(0.009135, 0.158954, 0.577539, 1),
    #     )
    # goal_material = blender_tools.create_material(
    #     "GoalWaypointMaterial",
    #     color=(0.097603, 0.428672, 0.068473, 1),
    #     )
    
    start_material = blender_tools.create_material(
        "StartWaypointMaterial",
        color=(0.0, 0.170, 0.001, 1),
        )
    
    goal_material = blender_tools.create_material(
        "GoalWaypointMaterial",
        color=(0.0, 0.862, 0.235, 1),
        )
    
    start_material_ini = blender_tools.create_material(
        "StartWaypointMaterialini",
        color=(0.391, 0.067, 0.000, 1),
        )
    
    goal_material_ini = blender_tools.create_material(
        "GoalWaypointMaterialini",
        color=(0.736, 0.732, 0.024, 1),
        )
    
    add_waypoint(blender_tools, start_time, final_time, scenario.q_start, base_name="StartWaypoint", material=start_material)
    add_waypoint(blender_tools, start_time, final_time, scenario.q_goal, base_name="GoalWaypoint", material=goal_material)
    add_waypoint(blender_tools, start_time, final_time, scenario.q_start, base_name="StartWaypoint_ini", material=start_material_ini)
    add_waypoint(blender_tools, start_time, final_time, scenario.q_goal, base_name="GoalWaypoint_ini", material=goal_material_ini)
    # you can just continue to add start and goal waypoints as pairs

    # Add the obstacles
    obs_material = blender_tools.create_material(
        "ObsMaterial",
        blend_method='BLEND',
        backface_culling=True,
        show_transparent_back=False,
        color = (0.947, 0.156, 0.098, 0.5),
        alpha=0.5,
        )
    obs_collection = blender_tools.create_find_collection("ObstacleCollection")

    for i, obs in enumerate(scenario.obs_mat):
        obs_name = f"Obstacle_{i}"
        if len(obs) == 6:
            mesh = trimesh.primitives.Box(extents=obs[3:6])
            pose = np.eye(4)
            pose[0:3,3] = obs[0:3]
            blender_tools.add_mesh(
                mesh,
                pose=pose,
                material=obs_material,
                collection=obs_collection,
                name=obs_name,
                )
        elif len(obs) == 4:
            mesh = trimesh.primitives.Sphere(radius=obs[3])
            pose = np.eye(4)
            pose[0:3,3] = obs[0:3]
            blender_tools.add_mesh(
                mesh,
                pose=pose,
                material=obs_material,
                collection=obs_collection,
                name=obs_name,
                smooth=True
                )

    # add a camera
    blender_tools.add_camera(
        location=(0, -2, 0.5),
        rotation=(np.pi/2, 0, 0),
        collection=blender_tools.create_find_collection("CameraCollection"),
        )

    # add a camera
    blender_tools.add_camera(
        location=(3.43, -3.098, 1.907),
        rotation=(1.2497, 0, 0.7542),
        collection=blender_tools.create_find_collection("CameraCollection"),
        )


    blender_tools.save(verbose=True)
    blender_tools.close()
    # import pdb; pdb.set_trace()
