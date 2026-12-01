"""Build a Gazebo Classic world from the common SO-101 scene description."""

import math
from pathlib import Path
import re
from xml.etree import ElementTree as ET


def _numbers(values) -> str:
    return ' '.join(format(value, '.12g') for value in values)


def _set_material(visual: ET.Element, rgba):
    material = visual.find('material')
    if material is not None:
        visual.remove(material)
    rgb = _numbers((*rgba[:3], 1.0))
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = rgb
    ET.SubElement(material, 'diffuse').text = rgb
    if rgba[3] < 1.0:
        ET.SubElement(visual, 'transparency').text = format(1.0 - rgba[3], '.12g')


def gazebo_model_name(obj, index: int) -> str:
    """Return the SDF model name used in Gazebo pose and contact messages."""
    name = re.sub(r'[^A-Za-z0-9_]+', '_', obj.name).strip('_') or 'object'
    return f'scene_{index}_{name}'


def _add_geometry(parent: ET.Element, obj):
    geometry = ET.SubElement(parent, 'geometry')
    shape = ET.SubElement(geometry, obj.kind)
    if obj.kind == 'mesh':
        ET.SubElement(shape, 'uri').text = str(obj.mesh)
        ET.SubElement(shape, 'scale').text = _numbers(obj.scale)
    elif obj.kind == 'box':
        ET.SubElement(shape, 'size').text = _numbers(obj.size)
    else:
        ET.SubElement(shape, 'radius').text = _numbers(obj.size[:1])
        if obj.kind == 'cylinder':
            ET.SubElement(shape, 'length').text = _numbers(obj.size[1:])


def _set_friction(collision: ET.Element, friction: float):
    surface = ET.SubElement(collision, 'surface')
    ode = ET.SubElement(ET.SubElement(surface, 'friction'), 'ode')
    ET.SubElement(ode, 'mu').text = _numbers((friction,))
    ET.SubElement(ode, 'mu2').text = _numbers((friction,))


def _add_object(world: ET.Element, obj, index: int, physics: bool):
    static = not physics or obj.mass_kg is None
    model = ET.SubElement(world, 'model', {'name': gazebo_model_name(obj, index)})
    ET.SubElement(model, 'static').text = str(static).lower()
    ET.SubElement(model, 'pose').text = _numbers((*obj.position, *obj.rpy))
    link = ET.SubElement(model, 'link', {'name': 'link'})
    if not static:
        if obj.inertia is None:
            raise ValueError(f'Dynamic object {obj.name!r} requires inertia about its center of mass.')
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = _numbers((obj.mass_kg,))
        ET.SubElement(inertial, 'pose').text = _numbers((*obj.com_xyz, 0, 0, 0))
        tensor = ET.SubElement(inertial, 'inertia')
        for component, value in zip(('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'), obj.inertia):
            ET.SubElement(tensor, component).text = _numbers((value,))

    visual = ET.SubElement(link, 'visual', {'name': 'visual'})
    _add_geometry(visual, obj)
    if obj.rgba is not None:
        _set_material(visual, obj.rgba)

    if physics:
        for part_index, part in enumerate(obj.collisions):
            collision = ET.SubElement(link, 'collision', {'name': f'collision_{part_index}'})
            ET.SubElement(collision, 'pose').text = _numbers((*part.position, *part.rpy))
            _add_geometry(collision, part)
            _set_friction(collision, obj.friction)


def build_world(scene, template: Path, destination: Path) -> None:
    """Apply the scene geometry, optional physics, and camera to the mirror world."""
    tree = ET.parse(template)
    world = tree.getroot().find('world')
    world.set('name', 'so101_mirror')
    world.remove(world.find("model[@name='lab_table']"))
    if scene.physics:
        world.find('gravity').text = _numbers(scene.gravity)

    ground = world.find("model[@name='lab_ground']")
    if scene.floor_rgba is None:
        world.remove(ground)
    else:
        link = ground.find('link')
        _set_material(link.find('visual'), scene.floor_rgba)
        if scene.physics:
            collision = ET.SubElement(link, 'collision', {'name': 'floor_collision'})
            geometry = ET.SubElement(collision, 'geometry')
            plane = ET.SubElement(geometry, 'plane')
            ET.SubElement(plane, 'normal').text = '0 0 1'
            ET.SubElement(plane, 'size').text = '10 10'
            _set_friction(collision, 1.0)
    world.find('scene/background').text = _numbers((*scene.background_rgb, 1.0))

    dx, dy, dz = (target - eye for eye, target in zip(scene.camera_xyz, scene.camera_target))
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    yaw = math.atan2(dy, dx)
    world.find('gui/camera/pose').text = _numbers((*scene.camera_xyz, 0.0, pitch, yaw))

    for index, obj in enumerate(scene.objects):
        _add_object(world, obj, index, scene.physics)
    ET.indent(tree, space='  ')
    tree.write(destination, encoding='utf-8', xml_declaration=True)
