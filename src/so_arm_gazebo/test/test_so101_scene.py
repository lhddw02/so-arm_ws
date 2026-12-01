import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from so_arm_gazebo.so101_gazebo_scene import build_world
from so_arm_gazebo.so101_scene import load_scene
from so_arm_gazebo.so101_source import _trajectory_angles


def test_sdf_keeps_collision_local_pose_and_body_mass(tmp_path):
    scene_path = tmp_path / 'scene.json'
    mesh_path = tmp_path / 'shape.stl'
    mesh_path.touch()
    scene_path.write_text(json.dumps({
        'physics': True, 'floor_rgba': None,
        'objects': [{
            'name': 'bottle', 'type': 'mesh', 'file': mesh_path.name,
            'pos_m': [1, 2, 3], 'rpy_deg': [0, 0, 90], 'mass_kg': 0.15,
            'com_m': [0, 0, 0.02], 'inertia_kg_m2': [0.01, 0.02, 0.025, 0, 0, 0],
            'collisions': [{'type': 'cylinder', 'size_m': [0.03, 0.15],
                            'pos_m': [0, 0, 0.08], 'rpy_deg': [90, 0, 0]}],
        }],
    }))
    scene = load_scene(str(scene_path))
    target = tmp_path / 'scene.world'
    template = Path(__file__).resolve().parents[1] / 'worlds' / 'fk_learning.world'
    build_world(scene, template, target)
    world = ET.parse(target)
    model = world.find(".//model[@name='scene_0_bottle']")
    assert world.find('.//world/gravity').text == '0 0 -9.81'
    assert model.findtext('static') == 'false'
    assert model.findtext('link/inertial/mass') == '0.15'
    assert model.findtext('link/visual/geometry/mesh/uri') == str(mesh_path)
    assert [float(value) for value in model.findtext('pose').split()] == pytest.approx(
        [1, 2, 3, 0, 0, math.pi / 2])
    assert [float(value) for value in model.findtext('link/collision/pose').split()] == pytest.approx(
        [0, 0, 0.08, math.pi / 2, 0, 0])


def test_unconfigured_legacy_scene_stays_kinematic(tmp_path):
    path = tmp_path / 'scene.json'
    path.write_text('{"objects":[{"name":"box","type":"box","size_m":[1,1,1]}]}')
    scene = load_scene(str(path))
    assert not scene.physics
    assert not scene.objects[0].collisions


def test_demo_interpolates_then_holds_final_pose(tmp_path):
    path = tmp_path / 'scene.json'
    path.write_text(json.dumps({'demo_trajectory': [
        {'time_s': 0, 'positions_rad': [0] * 6},
        {'time_s': 2, 'positions_rad': [1] * 6},
    ]}))
    trajectory = load_scene(str(path)).demo_trajectory
    assert _trajectory_angles(trajectory, 1.0) == [0.5] * 6
    assert _trajectory_angles(trajectory, 5.0) == [1.0] * 6
