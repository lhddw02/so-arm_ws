"""Render shared scene definitions in the Viser view."""

from threading import Lock
from xml.etree import ElementTree

import numpy as np
import trimesh
from trimesh.transformations import quaternion_from_euler

from .so101_gazebo_scene import gazebo_model_name
from .so101_scene import available_scenes, load_scene


def _rgb8(rgb):
    return tuple(round(channel * 255) for channel in rgb)


def _add_object(api, name, obj):
    pose = {'position': obj.position, 'wxyz': quaternion_from_euler(*obj.rpy)}
    if obj.kind == 'mesh':
        scene = trimesh.load_scene(obj.mesh, process=False)
        if not any(isinstance(mesh, trimesh.Trimesh) and len(mesh.faces)
                   for mesh in scene.geometry.values()):
            raise ValueError(f'No triangle meshes in {obj.mesh}')
        if obj.rgba is not None:
            color = (*_rgb8(obj.rgba[:3]), round(obj.rgba[3] * 255))
            for mesh in scene.geometry.values():
                if isinstance(mesh, trimesh.Trimesh):
                    mesh.visual = trimesh.visual.ColorVisuals(mesh, face_colors=color)
        scale = obj.scale
        if obj.mesh.suffix.lower() == '.dae':
            # Gazebo applies COLLADA's authored unit scale when reading a mesh;
            # trimesh leaves it as metadata when exporting the browser geometry.
            unit = ElementTree.parse(obj.mesh).getroot().find('./{*}asset/{*}unit')
            if unit is not None:
                scale = tuple(axis * float(unit.get('meter', 1.0)) for axis in scale)
        return api.add_glb(name, glb_data=scene.export(file_type='glb'), scale=scale, **pose)

    rgba = obj.rgba if obj.rgba is not None else (0.65, 0.65, 0.65, 1.0)
    appearance = {'color': _rgb8(rgba[:3]), 'opacity': rgba[3]}
    if obj.kind == 'box':
        return api.add_box(name, dimensions=obj.size, **pose, **appearance)
    if obj.kind == 'sphere':
        return api.add_icosphere(name, radius=obj.size[0], **pose, **appearance)
    radius, length = obj.size
    return api.add_cylinder(name, radius=radius, height=length, **pose, **appearance)


class ViserEnvironment:
    def __init__(self, server, robot_base, reference):
        self.server = server
        self.robot_base = robot_base
        self._lock = Lock()
        self._rendered = None
        self._serial = 0
        self._reference = reference
        self._name = self._load(reference)

        choices = tuple(dict.fromkeys((*available_scenes(), reference)))
        with server.gui.add_folder('Environment'):
            selector = server.gui.add_dropdown('Scene', choices, initial_value=reference)
            self._status = server.gui.add_text('Status', initial_value=self._name, disabled=True)
        self._choices = frozenset(choices)
        selector.on_update(self._on_select)

    @property
    def scene(self):
        return self._rendered[0]

    def update_body_poses(self, scene, message):
        """Apply Gazebo's world poses to the active scene's movable objects."""
        if len(message.name) != len(message.pose):
            return
        with self._lock:
            active, _, bodies = self._rendered
            if active is not scene or not bodies:
                return
            with self.server.atomic():
                for name, pose in zip(message.name, message.pose):
                    handle = bodies.get(name)
                    if handle is None:
                        continue
                    xyz = (pose.position.x, pose.position.y, pose.position.z)
                    rotation = pose.orientation
                    wxyz = (rotation.w, rotation.x, rotation.y, rotation.z)
                    if np.isfinite((*xyz, *wxyz)).all() and np.linalg.norm(wxyz) > 0:
                        handle.position = xyz
                        handle.wxyz = wxyz

    def _load(self, reference):
        scene = load_scene(reference)
        api = self.server.scene
        self._serial += 1
        frame = api.add_frame(f'/environment_{self._serial}', show_axes=False, visible=False)
        bodies = {}
        try:
            if scene.floor_rgba is not None:
                rgba = scene.floor_rgba
                api.add_box(f'{frame.name}/floor', dimensions=(10.0, 10.0, 0.002),
                            position=(0.0, 0.0, -0.001), color=_rgb8(rgba[:3]),
                            opacity=rgba[3], cast_shadow=False)
            for index, obj in enumerate(scene.objects):
                handle = _add_object(api, f'{frame.name}/object_{index}', obj)
                if scene.physics and obj.mass_kg is not None:
                    bodies[gazebo_model_name(obj, index)] = handle
        except Exception:
            frame.remove()
            raise

        with self.server.atomic():
            self.robot_base.position = scene.base_xyz
            self.robot_base.wxyz = quaternion_from_euler(*scene.base_rpy)
            rgb = np.asarray([[_rgb8(scene.background_rgb)]], dtype=np.uint8)
            api.set_background_image(rgb, format='png')
            self.server.initial_camera.position = scene.camera_xyz
            self.server.initial_camera.look_at = scene.camera_target
            for client in self.server.get_clients().values():
                client.camera.position = scene.camera_xyz
                client.camera.look_at = scene.camera_target
            if self._rendered is not None:
                self._rendered[1].remove()
            frame.visible = True
            self._rendered = (scene, frame, bodies)
        return scene.name

    def _on_select(self, event):
        if event.client_id is None:
            return
        selector = event.target
        with self._lock:
            reference = selector.value
            if reference == self._reference:
                return
            if reference not in self._choices:
                selector.value = self._reference
                return
            selector.disabled = True
            self._status.value = f'Loading {reference}…'
            try:
                name = self._load(reference)
                self._reference = reference
                self._name = name
                self._status.value = name
            except Exception as error:
                selector.value = self._reference
                self._status.value = f'{self._name} is still active. {error}'
            finally:
                selector.disabled = False
