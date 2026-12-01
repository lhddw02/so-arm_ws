"""Show the SO-ARM101 and its Gazebo contacts in a local Viser browser view."""

import argparse
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from gazebo_msgs.msg import ContactsState, ModelStates
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .so101_gazebo_scene import gazebo_model_name
from .so101_mirror import GAZEBO_TOPIC, JOINT_NAMES, SOURCE_TOPIC


_MAX_CONTACT_POINTS = 96
_STALE_AFTER = 1.0


class JointViewer(Node):
    def __init__(self, server, model, environment):
        joint_order = model.get_actuated_joint_names()
        if len(joint_order) != len(JOINT_NAMES) or set(joint_order) != set(JOINT_NAMES):
            raise ValueError(f'Expected SO-ARM101 actuated joints, got {joint_order}')

        super().__init__('so101_viser')
        self.server = server
        self.model = model
        self.environment = environment
        self.joint_order = joint_order
        self.scene = None
        self.gazebo_scene_id = None
        self.object_labels = {}
        self.last_sample = None
        self.last_contact_sample = None
        self.last_contact = None
        self.status = server.gui.add_text(
            'Physical arm', initial_value='Waiting for joint readings', disabled=True)
        with server.gui.add_folder('Joint angles (°)'):
            self.angle_fields = {
                name: server.gui.add_text(
                    name.replace('_', ' ').capitalize(), initial_value='—', disabled=True)
                for name in JOINT_NAMES
            }
        with server.gui.add_folder('Gazebo contacts') as contacts_folder:
            self.contacts_folder = contacts_folder
            self.contact_status = server.gui.add_text(
                'Status', initial_value='Waiting for Gazebo contacts', disabled=True)
        self.points = server.scene.add_point_cloud(
            '/gazebo_contacts', points=np.zeros((1, 3), dtype=np.float32), colors=(255, 65, 45),
            point_size=0.015, point_shape='circle', precision='float32', visible=False)
        self.model.update_cfg(np.zeros(len(self.joint_order)))
        self._refresh_scene()
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, SOURCE_TOPIC, self.on_encoder_state, sensor_qos)
        self.create_subscription(JointState, GAZEBO_TOPIC, self.on_simulated_joint_state, sensor_qos)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_body_states, sensor_qos)
        self.create_subscription(ContactsState, '/so101/contacts', self.on_contacts, sensor_qos)
        self.create_subscription(
            String, '/so101/gazebo_scene', self.on_gazebo_scene,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(0.25, self.check_freshness, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _matches_gazebo(self):
        return self.scene.physics and self.scene.scene_id == self.gazebo_scene_id

    def _refresh_scene(self):
        active = self.environment.scene
        if self.scene is active:
            return
        self.scene = active
        self.object_labels = {
            gazebo_model_name(obj, index): obj.name for index, obj in enumerate(active.objects)
        }
        self.contacts_folder.visible = active.physics
        self.status.label = 'Gazebo arm' if active.physics else 'Physical arm'
        self._reset_stream_status()

    def _reset_stream_status(self):
        self.last_sample = None
        self.last_contact_sample = None
        self.last_contact = None
        self.points.visible = False
        for field in self.angle_fields.values():
            field.value = '—'
        if self.scene.physics:
            self.status.value = ('Waiting for Gazebo joint readings' if self._matches_gazebo()
                                 else 'Waiting for matching Gazebo scene')
        else:
            self.status.value = 'Waiting for joint readings'
        self.contact_status.value = ('Waiting for Gazebo contacts' if self._matches_gazebo()
                                     else 'Waiting for matching Gazebo scene')

    def on_gazebo_scene(self, message):
        self._refresh_scene()
        if message.data != self.gazebo_scene_id:
            self.gazebo_scene_id = message.data
            if self.scene.physics:
                self._reset_stream_status()

    def on_encoder_state(self, message):
        self._refresh_scene()
        if not self.scene.physics:
            self._update_joints(message)

    def on_simulated_joint_state(self, message):
        self._refresh_scene()
        if self._matches_gazebo():
            self._update_joints(message)

    def _update_joints(self, message):
        if len(message.name) != len(JOINT_NAMES) or len(message.position) != len(JOINT_NAMES):
            return
        by_name = dict(zip(message.name, message.position))
        if set(by_name) != set(self.joint_order) or not all(map(math.isfinite, by_name.values())):
            return

        self.last_sample = time.monotonic()
        angles = np.asarray([by_name[name] for name in self.joint_order])
        with self.server.atomic():
            self.model.update_cfg(angles)
            for name, field in self.angle_fields.items():
                field.value = f'{math.degrees(by_name[name]):.1f}'
            if self.status.value != 'Live':
                self.status.value = 'Live'

    def on_body_states(self, message):
        self._refresh_scene()
        if self._matches_gazebo():
            self.environment.update_body_poses(self.scene, message)

    def _collision_label(self, name):
        parts = name.split('::')
        if 'so101' in parts:
            index = parts.index('so101') + 1
            return parts[index].removesuffix('_link').replace('_', ' ') if index < len(parts) else 'arm'
        if 'lab_ground' in parts:
            return 'floor'
        return next((self.object_labels[part] for part in parts if part in self.object_labels), parts[0])

    def on_contacts(self, message):
        self._refresh_scene()
        if not self._matches_gazebo():
            return
        self.last_contact_sample = time.monotonic()
        points = []
        pairs = {}
        for state in message.states:
            first = self._collision_label(state.collision1_name)
            second = self._collision_label(state.collision2_name)
            # Keep fixture contacts visible without letting them obscure an
            # arm-to-prop collision in the short browser status field.
            pairs.setdefault(f'{first} ↔ {second}', 'base' in (first, second))
            for point in state.contact_positions:
                xyz = (point.x, point.y, point.z)
                if all(map(math.isfinite, xyz)) and len(points) < _MAX_CONTACT_POINTS:
                    points.append(xyz)
        with self.server.atomic():
            if pairs:
                self.last_contact = '; '.join(sorted(pairs, key=pairs.get)[:3])
                self.contact_status.value = self.last_contact
            else:
                self.contact_status.value = (f'Clear · last: {self.last_contact}' if self.last_contact else 'Clear')
            if points:
                self.points.points = np.asarray(points, dtype=np.float32)
            self.points.visible = bool(points)

    def check_freshness(self):
        self._refresh_scene()
        now = time.monotonic()
        if self.last_sample is not None and now - self.last_sample > _STALE_AFTER:
            self.status.value = 'Signal lost · last pose shown'
        if self.last_contact_sample is not None and now - self.last_contact_sample > _STALE_AFTER:
            self.contact_status.value = 'Contact stream paused or offline'
            self.points.visible = False


def main(args=None):
    arguments = sys.argv if args is None else [sys.argv[0], *args]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=Path, metavar='PATH',
                        help='SO-ARM101 URDF with its relative mesh paths intact')
    parser.add_argument('--port', type=int, default=8080, help='Local browser port (default: 8080)')
    parser.add_argument('--scene', default='tabletop', help='Scene name or a scene file path')
    options = parser.parse_args(remove_ros_args(arguments)[1:])
    urdf_path = options.urdf.expanduser().resolve()
    if not urdf_path.is_file():
        parser.error(f'URDF file does not exist: {urdf_path}')
    if not 1 <= options.port <= 65535:
        parser.error('--port must be between 1 and 65535')

    try:
        import viser
        from viser.extras import ViserUrdf
        from .so101_viser_scene import ViserEnvironment
    except ImportError as error:
        parser.error(f'Viser dependencies are unavailable in this Python environment: {error}')

    rclpy.init(args=arguments)
    server = None
    viewer = None
    try:
        server = viser.ViserServer(host='127.0.0.1', port=options.port, label='SO-ARM101')
        server.scene.set_up_direction('+z')
        robot_base = server.scene.add_frame('/robot', show_axes=False)
        environment = ViserEnvironment(server, robot_base, options.scene)
        model = ViserUrdf(server, urdf_path, root_node_name='/robot')
        viewer = JointViewer(server, model, environment)
        rclpy.spin(viewer)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as error:
        parser.exit(1, f'SO-101 Viser: {error}\n')
    finally:
        if viewer is not None:
            viewer.destroy_node()
        if server is not None:
            server.stop()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
