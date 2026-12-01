"""Read shared SO-101 scene manifests and resolve their assets."""

from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from .so101_mirror import JOINT_NAMES


Vector3 = tuple[float, float, float]
Color = tuple[float, float, float, float]
MESH_SUFFIXES = {'.obj', '.stl', '.dae'}
DEFAULT_BACKGROUND = (0.85, 0.90, 0.95)
DEFAULT_FLOOR = (0.48, 0.50, 0.54, 1.0)
_PRIMITIVE_DIMS = {'box': ('size_m', 3), 'sphere': ('radius_m', 1),
                   'cylinder': ('size_m', 2)}


@dataclass(frozen=True)
class Shape:
    kind: str
    position: Vector3
    rpy: Vector3
    size: tuple[float, ...]
    mesh: Path | None
    scale: Vector3


@dataclass(frozen=True)
class SceneObject(Shape):
    name: str
    rgba: Color | None
    collisions: tuple[Shape, ...]
    mass_kg: float | None
    com_xyz: Vector3
    inertia: tuple[float, ...] | None
    friction: float


@dataclass(frozen=True)
class Scene:
    name: str
    base_xyz: Vector3
    base_rpy: Vector3
    camera_xyz: Vector3
    camera_target: Vector3
    background_rgb: Vector3
    floor_rgba: Color | None
    objects: tuple[SceneObject, ...]
    physics: bool
    scene_id: str
    gravity: Vector3
    demo_trajectory: tuple[tuple[float, tuple[float, ...]], ...]


def _scene_directories() -> tuple[Path, ...]:
    share = Path(get_package_share_directory('so_arm_gazebo'))
    directories = []
    if override := os.environ.get('SO101_SCENES_DIR'):
        directories.append(Path(override).expanduser())
    if (source_path := share / 'so101_scenes_path').is_file():
        directories.append(Path(source_path.read_text(encoding='utf-8').strip()))
    directories.append(share / 'scenes')
    return tuple(dict.fromkeys(path for path in directories if path.is_dir()))


def available_scenes() -> tuple[str, ...]:
    """List launchable scene presets in the source and installed catalogs."""
    names = set()
    for directory in _scene_directories():
        for path in directory.iterdir():
            suffix = path.suffix.lower()
            if path.is_file() and suffix in {'.json', *MESH_SUFFIXES}:
                names.add(path.stem if path.suffix == '.json' else path.name)
            elif (path / 'scene.json').is_file():
                names.add(path.name)
    return tuple(sorted(names))


def _scene_path(reference: str) -> Path:
    if not reference.strip():
        raise ValueError('Scene name or file path is empty.')
    path = Path(reference).expanduser()
    candidates = [path]
    if not path.is_absolute():
        candidates.extend(directory / path for directory in _scene_directories())
    for candidate in candidates:
        entries = [candidate, candidate / 'scene.json']
        if candidate.name and not candidate.suffix:
            entries.append(candidate.with_suffix('.json'))
        for entry in entries:
            if entry.is_file():
                return entry.resolve()
    raise FileNotFoundError(f'Scene {reference!r} was not found. Use a catalog name or a scene file path.')


def _vector(value, length, label):
    if not isinstance(value, (list, tuple)) or len(value) != length or not all(
        type(item) in (int, float) and math.isfinite(item) for item in value
    ):
        raise ValueError(f'{label} needs {length} finite numbers')
    return tuple(float(item) for item in value)


def _color(value, length, label):
    result = _vector(value, length, label)
    if any(channel < 0 or channel > 1 for channel in result):
        raise ValueError(f'{label} channels must be between 0 and 1')
    return result


def _radians(value, label):
    return tuple(math.radians(angle) for angle in _vector(value, 3, label))


def _mesh_path(value, directory):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('mesh file must be a path')
    path = (directory / Path(value).expanduser()).resolve(strict=True)
    if not path.is_file() or path.suffix.lower() not in MESH_SUFFIXES:
        raise ValueError(f'Unsupported mesh {path}. Use OBJ, STL or DAE.')
    return path


def _geometry(data, directory, name, *, local_default=False):
    kind = data.get('type')
    if not isinstance(kind, str) or kind not in {'mesh', *_PRIMITIVE_DIMS}:
        raise ValueError(f'{name}.type must be box, sphere, cylinder or mesh')
    position = (0, 0, 0) if local_default else _vector(data.get('pos_m', (0, 0, 0)), 3, f'{name}.pos_m')
    rpy = (0, 0, 0) if local_default else _radians(data.get('rpy_deg', (0, 0, 0)), f'{name}.rpy_deg')
    if kind == 'mesh':
        scale = data.get('scale', 1)
        if type(scale) in (int, float):
            scale = (scale,) * 3
        scale = _vector(scale, 3, f'{name}.scale')
        if min(scale) <= 0:
            raise ValueError(f'{name}.scale must be positive')
        return Shape(kind, position, rpy, (), _mesh_path(data.get('file'), directory), scale)
    key, length = _PRIMITIVE_DIMS[kind]
    value = data.get(key)
    size = _vector((value,) if length == 1 else value, length, f'{name}.{key}')
    if min(size) <= 0:
        raise ValueError(f'{name}.{key} must be positive')
    return Shape(kind, position, rpy, size, None, (1, 1, 1))


def _scene_object(data, directory, physics):
    name = data.get('name')
    if not isinstance(name, str) or not name.strip() or '/' in name:
        raise ValueError('each object needs a name without a slash')
    shape = _geometry(data, directory, name)
    default_color = None if shape.kind == 'mesh' else (0.7, 0.7, 0.7, 1)
    color = data.get('rgba', default_color)
    rgba = _color(color, 4, f'{name}.rgba') if color is not None else None
    collisions = ()
    if 'collisions' in data:
        entries = data['collisions']
        if not isinstance(entries, list) or any(not isinstance(entry, dict) for entry in entries):
            raise ValueError(f'{name}.collisions must be a list of shapes')
        collisions = tuple(_geometry(entry, directory, f'{name}.collisions[{index}]')
                           for index, entry in enumerate(entries))
    elif physics:
        collisions = (_geometry(data, directory, name, local_default=True),)

    friction, = _vector((data.get('friction', 0.7),), 1, f'{name}.friction')
    if friction < 0:
        raise ValueError(f'{name}.friction must be nonnegative')
    mass, inertia = None, None
    com = _vector(data.get('com_m', (0, 0, 0)), 3, f'{name}.com_m')
    if data.get('mass_kg') is not None:
        mass, = _vector((data['mass_kg'],), 1, f'{name}.mass_kg')
        if mass <= 0 or not collisions:
            raise ValueError(f'{name} needs a positive mass and at least one collision shape')
        inertia = _vector(data.get('inertia_kg_m2'), 6, f'{name}.inertia_kg_m2')
        xx, yy, zz, xy, xz, yz = inertia
        determinant = xx * yy * zz + 2 * xy * xz * yz - xx * yz**2 - yy * xz**2 - zz * xy**2
        if xx <= 0 or xx * yy - xy**2 <= 0 or determinant <= 0:
            raise ValueError(f'{name}.inertia_kg_m2 must be positive definite')
    return SceneObject(shape.kind, shape.position, shape.rpy, shape.size, shape.mesh, shape.scale,
                       name, rgba, collisions, mass, com, inertia, friction)


def _demo_trajectory(entries):
    if not isinstance(entries, list):
        raise ValueError('demo_trajectory must be a list of waypoints')
    path = []
    for index, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise ValueError(f'demo_trajectory[{index}] must be an object')
        elapsed, = _vector((entry.get('time_s'),), 1, f'demo_trajectory[{index}].time_s')
        angles = _vector(entry.get('positions_rad'), len(JOINT_NAMES),
                         f'demo_trajectory[{index}].positions_rad')
        if any(abs(angle) > math.pi for angle in angles):
            raise ValueError('demo_trajectory angles must be between -pi and pi radians')
        if (not path and elapsed != 0) or (path and elapsed <= path[-1][0]):
            raise ValueError('demo_trajectory must start at zero with increasing times')
        path.append((elapsed, angles))
    if len(path) == 1:
        raise ValueError('demo_trajectory needs at least two waypoints')
    return tuple(path)


def _parse_scene(path, data) -> Scene:
    if not isinstance(data, dict) or data.get('version', 1) != 1:
        raise ValueError('expected a scene JSON object with version 1')
    if 'mjcf' in data:
        raise ValueError('use a shared scene JSON with visual objects, such as the supplied demo_classroom')
    name = data.get('name', path.stem)
    if not isinstance(name, str) or not name.strip():
        raise ValueError('scene name must be text')
    base = _vector(data.get('arm_pos_m', (0, 0, 0)), 3, 'arm_pos_m')
    rotation = _radians(data.get('arm_rpy_deg', (0, 0, 0)), 'arm_rpy_deg')
    eye = _vector(data.get('camera_pos_m', (base[0] + 0.55, base[1] - 0.65, base[2] + 0.42)),
                  3, 'camera_pos_m')
    target = _vector(data.get('camera_target_m', (base[0], base[1], base[2] + 0.15)),
                     3, 'camera_target_m')
    if eye == target:
        raise ValueError('camera position and target must be different')
    background = _color(data.get('background_rgb', DEFAULT_BACKGROUND), 3, 'background_rgb')
    floor = data.get('floor_rgba', DEFAULT_FLOOR)
    floor = _color(floor, 4, 'floor_rgba') if floor is not None else None
    entries = data.get('objects', [])
    if not isinstance(entries, list) or any(not isinstance(entry, dict) for entry in entries):
        raise ValueError('objects must be a list of objects')
    physics = data.get('physics', False)
    if type(physics) is not bool:
        raise ValueError('physics must be true or false')
    gravity = _vector(data.get('gravity_m_s2', (0, 0, -9.81)), 3, 'gravity_m_s2')
    objects = tuple(_scene_object(entry, path.parent, physics) for entry in entries)
    if len({entry.name for entry in objects}) != len(objects):
        raise ValueError('object names must be unique')
    canonical = json.dumps(data, sort_keys=True, separators=(',', ':')).encode('utf-8')
    scene_id = hashlib.sha256(canonical).hexdigest()
    trajectory = _demo_trajectory(data.get('demo_trajectory', []))
    return Scene(name, base, rotation, eye, target, background, floor, objects, physics,
                 scene_id, gravity, trajectory)


def load_scene(reference: str) -> Scene:
    """Load a scene by catalog name, manifest path or supported mesh path."""
    path = _scene_path(reference)
    try:
        if path.suffix.lower() in MESH_SUFFIXES:
            return _parse_scene(path, {'objects': [{'name': 'mesh', 'type': 'mesh', 'file': path.name}]})
        if path.suffix.lower() != '.json':
            raise ValueError('use a scene JSON or an OBJ, STL or DAE file')
        return _parse_scene(path, json.loads(path.read_text(encoding='utf-8')))
    except (OSError, ValueError) as exc:
        raise ValueError(f'{path}: {exc}') from exc
