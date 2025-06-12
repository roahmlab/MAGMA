import os
from typing import Tuple
import numpy as np
import trimesh
from enum import Enum
import warnings
import bpy


def get_next_available_filename(base_path):
    directory, filename = os.path.split(base_path)
    name, extension = os.path.splitext(filename)
    
    counter = 0
    new_path = os.path.join(directory, f"{name}{extension}")

    while os.path.exists(new_path) and os.path.isfile(new_path):
        counter += 1
        new_path = os.path.join(directory, f"{name}_{counter}{extension}")

    return new_path


class BlendMethod(str, Enum):
    OPAQUE = 'OPAQUE'
    ALPHA_CLIP = 'CLIP'
    ALPHA_HASHED = 'HASHED'
    ALPHA_BLEND = 'BLEND'


class ShadowMethod(str, Enum):
    NONE = 'NONE'
    OPAQUE = 'OPAQUE'
    ALPHA_CLIP = 'ALPHA_CLIP'
    ALPHA_HASHED = 'ALPHA_HASHED'


class BlenderTools:
    file_opened = False

    def __init__(self):
        self.filename = None
        self.scene = None
        self.scene_map_mesh = None
        self.scene_map_name = None
        self.fps = None
    
    def open_blender_file(self, filename="blender_render.blend", overwrite=False, append=False, warn=True):
        ''' Open or create a blender file for rendering.
        
        Args:
            filename: str
                The filename to open or create.
            overwrite: bool
                Whether to overwrite the file if it already exists.
            append: bool
                Whether to append to the file if it already exists.
            warn: bool
                Whether to warn if the file already exists.
        '''
        if BlenderTools.file_opened:
            raise ValueError("A blender file is already open. Close the current file before opening a new one.")
        
        create_empty = overwrite
        if os.path.exists(filename) and (not overwrite or append):
            if warn:
                warnings.warn(f"File {filename} already exists. Set overwrite=True to overwrite or append=True to append. Creating new file.")
            filename = get_next_available_filename(filename)
            print("Saving blend file to: ", filename)
            create_empty = True
        elif overwrite and append:
            raise ValueError("Cannot overwrite and append at the same time.")
        elif not os.path.exists(filename):
            print("Saving blend file to: ", filename)
            create_empty = True
        
        BlenderTools.file_opened = True
        self.filename = filename

        if create_empty:
            bpy.ops.wm.read_factory_settings(use_empty=True)
            self.save(verbose=False, filename=filename)
            bpy.context.preferences.filepaths.save_version = 0
        else:
            bpy.ops.wm.open_mainfile(filepath=filename)
            bpy.context.preferences.filepaths.save_version = 1

    def set_scene(self, scene_name = "Scene"):
        '''Create a scene for rendering.'''
        self.scene = bpy.data.scenes.get(scene_name)
        if self.scene is None:
            self.scene = bpy.data.scenes.new(scene_name)
        self.fps = self.scene.render.fps
        self.scene_map_mesh = {}
        self.scene_map_name = {}
    
    def create_material(
            self,
            material_name = "Material",
            blend_method: BlendMethod = 'OPAQUE',
            shadow_method: ShadowMethod = 'NONE',
            backface_culling: bool = False,
            show_transparent_back: bool = True,
            color: Tuple[float, float, float, float] = (0.8, 0.8, 0.8, 1.0),
            alpha: float = 1.0,
        ):
        '''Create a material for rendering.'''
        if blend_method not in list(BlendMethod):
            raise ValueError(f"Blend method {blend_method} not recognized.")
        if shadow_method not in list(ShadowMethod):
            raise ValueError(f"Shadow method {shadow_method} not recognized.")
        mat = bpy.data.materials.new(name=material_name)
        mat.blend_method = blend_method
        mat.shadow_method = shadow_method
        mat.show_transparent_back = show_transparent_back
        mat.use_backface_culling = backface_culling
        mat.use_nodes = True
        robot_principled = mat.node_tree.nodes["Principled BSDF"]
        robot_principled.inputs["Base Color"].default_value = color
        robot_principled.inputs["Alpha"].default_value = alpha
        return mat
    
    def find_material(self, material_name):
        '''Find a material by name.'''
        mat = bpy.data.materials.get(material_name)
        if mat is None:
            raise ValueError(f"Material {material_name} not found.")
        return mat
    
    def create_find_collection(
            self,
            collection_name = None,
            parent_collection = None,
        ):
        if isinstance(collection_name, bpy.types.Collection):
            return collection_name
        if collection_name is None:
            return self.scene.collection
        collection = bpy.data.collections.get(collection_name)
        if collection is None:
            collection = bpy.data.collections.new(collection_name)
            if parent_collection is not None:
                parent_collection.children.link(collection)
            else:
                self.scene.collection.children.link(collection)
        return collection
    
    def basic_init(self):
        '''Basic initialization for rendering.'''
        self.set_scene()
        self._create_light()
        self.set_frame_info(60,60,(600,600))
        self.scene.render.fps_base = 1.0
        self.scene.render.resolution_percentage = 100

    def _create_light(self, collection = None):
        light_data = bpy.data.lights.new(name="light-data", type='AREA')
        light_data.energy = 100
        light_data.size = 3.5
        light_object = bpy.data.objects.new(name="light-object", object_data=light_data)
        light_object.location = (0, 0, 1.5)
        if collection is None:
            collection = bpy.context.collection
        collection.objects.link(light_object)
        return light_object
    
    def add_mesh(
            self,
            mesh: trimesh.Trimesh,
            pose: np.ndarray = np.eye(4),
            material: bpy.types.Material = None,
            collection: bpy.types.Collection = None,
            name: str = "mesh",
            smooth: bool = False,
        ):
        bpy_mesh = bpy.data.meshes.new(name)
        bpy_mesh.from_pydata(mesh.vertices, [], mesh.faces, shade_flat=not smooth)
        bpy_obj = bpy.data.objects.new(name, bpy_mesh)
        bpy_obj.rotation_mode = 'QUATERNION'
        bpy_obj.location = pose[:3,3]
        bpy_obj.rotation_quaternion = trimesh.transformations.quaternion_from_matrix(pose)
        if smooth:
            bpy_obj.data.use_auto_smooth = True
        if material is not None:
            bpy_obj.data.materials.append(material)
        if collection is None:
            collection = bpy.context.collection
        collection.objects.link(bpy_obj)
        self.scene_map_mesh[mesh] = bpy_obj
        self.scene_map_name[name] = bpy_obj
        return bpy_obj
    
    def manage_mesh(
            self,
            mesh: trimesh.Trimesh,
            name: str = "mesh",
        ):
        bpy_obj = bpy.data.objects.get(name)
        if bpy_obj is None:
            raise ValueError(f"Object {name} not found.")
        self.scene_map_mesh[mesh] = bpy_obj
        self.scene_map_name[name] = bpy_obj
        return bpy_obj

    def set_frame_info(self, final_frame = None, render_fps = None, render_size = (None, None)):
        if render_fps is not None:
            self.scene.render.fps = render_fps
            self.fps = render_fps
        if final_frame is not None:
            self.scene.frame_end = final_frame
        if render_size[0] is not None:
            self.scene.render.resolution_x = render_size[0]
        if render_size[1] is not None:
            self.scene.render.resolution_y = render_size[1]

    def save(self, verbose=False, filename=None):
        '''Save the current scene to a file.'''
        save_new = False
        if self.filename is None:
            raise RuntimeError("No file open to save.")
        if filename is not None:
            filename = self.filename
            save_new = True
        if not verbose:
            import io
            from contextlib import redirect_stdout
            stdout = io.StringIO()
            with redirect_stdout(stdout):
                if save_new:
                    bpy.ops.wm.save_as_mainfile(filepath=filename, compress=True)
                else:
                    bpy.ops.wm.save_mainfile(compress=True)
        else:
            if save_new:
                bpy.ops.wm.save_as_mainfile(filepath=filename, compress=True)
            else:
                bpy.ops.wm.save_mainfile(compress=True)
    
    def close(self):
        '''Close the current scene.'''
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.filename = None
        self.scene = None
        self.scene_map_mesh = None
        self.scene_map_name = None
        BlenderTools.file_opened = False

    def keyframe_pose(self, bpy_obj, pose, frame):
        old_frame = self.get_frame()
        self.set_frame(frame)
        bpy_obj.location = pose[:3,3]
        bpy_obj.rotation_quaternion = trimesh.transformations.quaternion_from_matrix(pose)
        bpy_obj.keyframe_insert(data_path="location", frame=frame)
        bpy_obj.keyframe_insert(data_path="rotation_quaternion", frame=frame)
        self.set_frame(old_frame)

    def keyframe_show_hide(self, bpy_obj, frame, show=True):
        old_frame = self.get_frame()
        self.set_frame(frame)
        bpy_obj.hide_render = not show
        bpy_obj.hide_viewport = not show
        bpy_obj.keyframe_insert(data_path="hide_render", frame=frame)
        bpy_obj.keyframe_insert(data_path="hide_viewport", frame=frame)
        self.set_frame(old_frame)
    
    def get_managed_mesh(self, mesh):
        bpy_obj = self.scene_map_mesh.get(mesh)
        if bpy_obj is None:
            raise ValueError(f"Mesh {mesh} not found in managed scene.")
        return bpy_obj
    
    def get_managed_name(self, name):
        bpy_obj = self.scene_map_name.get(name)
        if bpy_obj is None:
            raise ValueError(f"Object {name} not found in managed scene.")
        return bpy_obj
    
    def get_unmanaged_name(self, name):
        bpy_obj = bpy.data.objects.get(name)
        if bpy_obj is None:
            raise ValueError(f"Object {name} not found in scene.")
        return bpy_obj

    def set_frame(self, frame):
        self.scene.frame_set(frame)
    
    def get_frame(self):
        return self.scene.frame_current
    
    def add_camera(self, location, rotation, name="Camera", collection=None):
        with bpy.context.temp_override(scene=self.scene):
            bpy.ops.object.camera_add(location=location, rotation=rotation)
            bpy_obj = bpy.context.object
            bpy_obj.name = name
            bpy.context.collection.objects.unlink(bpy_obj)
        if collection is None:
            collection = bpy.context.collection
        collection.objects.link(bpy_obj)
        return bpy_obj
