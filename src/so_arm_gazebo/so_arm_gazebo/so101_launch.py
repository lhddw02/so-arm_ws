"""Shared launch setup for the SO-101 joint source and both viewers."""

import math
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from .so101_mirror import GAZEBO_TOPIC, default_urdf


def _gazebo_description(urdf, scene):
    """Anchor the robot at the shared scene pose without changing joint frames."""
    robot = ET.parse(urdf).getroot()
    robot.set('name', 'so101')
    for link in robot.findall('link'):
        if scene.physics:
            # The arm tracks measured angles without its own weight pulling it
            # off target. Reconstructed dynamic props still have gravity.
            properties = ET.SubElement(robot, 'gazebo', {'reference': link.attrib['name']})
            ET.SubElement(properties, 'gravity').text = 'false'
        else:
            for collision in link.findall('collision'):
                link.remove(collision)
    for mesh in robot.iter('mesh'):
        path = (urdf.parent / mesh.attrib['filename']).resolve(strict=True)
        mesh.set('filename', path.as_uri())
    # ODE clamps SetPosition to the simulated stops. Accept all principal
    # angles from a real arm, including travel beyond nominal CAD limits.
    for limit in robot.findall("./joint[@type='revolute']/limit"):
        limit.set('lower', str(-math.pi))
        limit.set('upper', str(math.pi))

    ET.SubElement(robot, 'link', {'name': 'world'})
    joint = ET.SubElement(robot, 'joint', {'name': 'world_to_base', 'type': 'fixed'})
    ET.SubElement(joint, 'parent', {'link': 'world'})
    ET.SubElement(joint, 'child', {'link': 'base_link'})
    ET.SubElement(joint, 'origin', {
        'xyz': ' '.join(map(str, scene.base_xyz)),
        'rpy': ' '.join(map(str, scene.base_rpy)),
    })
    gazebo = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', {
        'name': 'so101_mirror', 'filename': 'libso101_mirror_plugin.so',
    })
    ET.SubElement(plugin, 'physics').text = str(scene.physics).lower()
    ET.SubElement(plugin, 'scene_id').text = scene.scene_id
    return ET.tostring(robot, encoding='unicode')


def _shutdown(reason):
    return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]


def _shutdown_when_exited(process, label):
    def stop(event, context):
        if context.is_shutdown:
            return []
        return _shutdown(f'{label} stopped with exit code {event.returncode}.')

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=stop))


def _mirror_python(context, *, use_sdk, use_viser):
    configured = LaunchConfiguration('python_executable').perform(context)
    mirror_venv = Path.home() / '.venvs' / 'so101-mirror' / 'bin' / 'python'
    # LeRobot may be active in the shell, while Humble's rclpy extension
    # requires the Python ABI of the ROS installation.
    if configured:
        python = Path(configured).expanduser()
    elif mirror_venv.is_file():
        python = mirror_venv
    elif os.environ.get('VIRTUAL_ENV'):
        python = Path(os.environ['VIRTUAL_ENV']) / 'bin' / 'python'
    else:
        python = Path(sys.executable)
    if not python.is_absolute() or not python.is_file() or not os.access(python, os.X_OK):
        raise ValueError(f'Choose an absolute path to a Python executable, got {python}.')

    imports = [
        'import sys',
        f'expected = {sys.version_info[:2]!r}',
        'if sys.version_info[:2] != expected:',
        '    raise SystemExit(f"ROS needs Python {expected[0]}.{expected[1]}; got {sys.version.split()[0]}.")',
        'import rclpy',
    ]
    if use_sdk:
        imports.append('import scservo_sdk')
    if use_viser:
        imports.append('from viser.extras import ViserUrdf')
    result = subprocess.run([str(python), '-c', '\n'.join(imports)],
                            capture_output=True, text=True, timeout=15, check=False)
    if result.returncode:
        lines = [line for line in result.stderr.splitlines() if line.strip()]
        detail = next((line for line in reversed(lines) if 'Error:' in line),
                      lines[-1] if lines else f'Exited with code {result.returncode}.')
        raise RuntimeError(f'SO-101 mirror could not load its Python dependencies using {python}. '
                           f'{detail} See “Set up and launch the viewers” in the so-arm_ws README.')
    return str(python)


def _source_cli_args(context, urdf, demo, scene):
    arguments = ['--urdf', str(urdf)]
    if demo:
        arguments.append('--demo')
        demo_scene = LaunchConfiguration('demo_scene').perform(context) or scene
        if demo_scene:
            arguments += ['--demo-scene', demo_scene]
        return arguments

    port = LaunchConfiguration('port').perform(context)
    calibration = LaunchConfiguration('calibration').perform(context)
    if not port.strip() or not calibration.strip():
        raise ValueError('Live mirroring requires port:= and calibration:=. Use demo:=true to test.')
    calibration_path = Path(calibration).expanduser().resolve()
    if not calibration_path.is_file():
        raise ValueError(f'Calibration file does not exist: {calibration_path}')
    arguments += ['--port', port, '--calibration', str(calibration_path)]
    if IfCondition(LaunchConfiguration('release_torque')).evaluate(context):
        arguments.append('--release-torque')
    return arguments


def _gazebo_actions(package, lib, urdf, scene_reference, after_spawn):
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    from .so101_gazebo_scene import build_world
    from .so101_scene import load_scene

    share = Path(get_package_share_directory(package))
    scene = load_scene(scene_reference)
    description = _gazebo_description(urdf, scene)
    world_directory = TemporaryDirectory(prefix='so101-gazebo-')
    world = Path(world_directory.name) / 'scene.world'
    try:
        build_world(scene, share / 'worlds' / 'fk_learning.world', world)
    except Exception:
        world_directory.cleanup()
        raise

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('gazebo_ros')) / 'launch' / 'gazebo.launch.py')),
        launch_arguments={
            'world': str(world),
            'gui': LaunchConfiguration('gui'),
            'pause': 'false',
            'server_required': 'true',
            'gui_required': 'true',
        }.items(),
    )
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='so101',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(description, value_type=str),
        }],
        remappings=[('joint_states', GAZEBO_TOPIC)],
    )
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        prefix=sys.executable,
        output='screen',
        arguments=['-entity', 'so101', '-topic', '/so101/robot_description', '-timeout', '60'],
    )

    def start_after_spawn(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return _shutdown(f'SO101 Gazebo spawn stopped with exit code {event.returncode}.')
        return after_spawn

    def cleanup_world(_):
        world_directory.cleanup()

    plugin_paths = [str(lib), os.environ.get('GAZEBO_PLUGIN_PATH')]
    return [
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', os.pathsep.join(filter(None, plugin_paths))),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_world)])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=start_after_spawn)),
        _shutdown_when_exited(state_publisher, 'SO101 robot state publisher'),
        gazebo,
        state_publisher,
        spawn,
    ]


def _setup(context, *, source, gazebo, viser):
    package = 'so_arm_gazebo'
    lib = Path(get_package_prefix(package)) / 'lib'
    urdf = default_urdf(LaunchConfiguration('arm').perform(context))
    scene = LaunchConfiguration('scene').perform(context) if gazebo or viser else None
    demo = source and IfCondition(LaunchConfiguration('demo')).evaluate(context)
    show_viser = viser and (not gazebo or IfCondition(LaunchConfiguration('viser')).evaluate(context))
    source_args = _source_cli_args(context, urdf, demo, scene) if source else []
    processes = []
    handlers = []
    if source or show_viser:
        python = _mirror_python(context, use_sdk=source and not demo, use_viser=show_viser)
        if source:
            reader = ExecuteProcess(
                cmd=[python, str(lib / package / 'so101_source'), *source_args],
                name='so101_source',
                output='screen',
            )
            processes.append(reader)
            handlers.append(_shutdown_when_exited(reader, 'SO101 joint source'))
        if show_viser:
            viewer = ExecuteProcess(
                cmd=[python, str(lib / package / 'so101_viser'), '--urdf', str(urdf),
                     '--port', LaunchConfiguration('viser_port'), '--scene', scene],
                name='so101_viser',
                output='screen',
            )
            processes.append(viewer)
            handlers.append(_shutdown_when_exited(viewer, 'SO101 Viser'))

    # In the combined launch, wait for Gazebo to finish spawning before
    # starting the reader and optional Viser viewer.
    if gazebo:
        return [*handlers, *_gazebo_actions(package, lib, urdf, scene, processes)]
    return [*handlers, *processes]


def mirror_launch(*, source=False, gazebo=False, viser=False):
    """Declare the options needed by the enabled SO-101 components."""
    arguments = [
        DeclareLaunchArgument('arm', default_value='follower', choices=('follower', 'leader'),
                              description='SO-ARM101 model and calibration convention.'),
    ]
    if gazebo or viser:
        arguments.append(DeclareLaunchArgument(
            'scene', default_value='tabletop', description='Scene ID or path to a scene file.'))
    if gazebo:
        arguments.append(DeclareLaunchArgument(
            'gui', default_value='true', description='Show the Gazebo GUI.'))
    if viser:
        arguments.append(DeclareLaunchArgument(
            'viser_port', default_value='8080', description='Viser HTTP port.'))
    if gazebo and viser:
        arguments.append(DeclareLaunchArgument(
            'viser', default_value='true', description='Start the Viser viewer.'))
    if source or viser:
        arguments.append(DeclareLaunchArgument(
            'python_executable', default_value='',
            description='Absolute path to a ROS-compatible Python interpreter.'))
    if source:
        arguments.extend([
            DeclareLaunchArgument('port', default_value='', description='Physical arm serial port.'),
            DeclareLaunchArgument('calibration', default_value='',
                                  description='Calibration JSON file for the physical arm.'),
            DeclareLaunchArgument('demo', default_value='false',
                                  description='Use generated joint angles with no physical arm.'),
            DeclareLaunchArgument('demo_scene', default_value='',
                                  description='Scene with authored joint poses for demo mode.'),
            DeclareLaunchArgument('release_torque', default_value='false',
                                  description='Disable physical motor torque for hand guiding.'),
        ])
    return LaunchDescription([
        *arguments,
        OpaqueFunction(function=_setup, kwargs={'source': source, 'gazebo': gazebo, 'viser': viser}),
    ])
