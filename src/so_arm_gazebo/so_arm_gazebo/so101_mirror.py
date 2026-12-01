"""Joint names and model data shared by the SO-101 mirror tools."""

from math import isfinite
from pathlib import Path
from xml.etree import ElementTree


JOINT_NAMES = (
    'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper',
)
SOURCE_TOPIC = '/so101/physical_joint_states'
GAZEBO_TOPIC = '/so101/gazebo_joint_states'

_MODEL_FILES = {
    'follower': 'so101_new_calib.urdf',
    'leader': 'so101_leader_new_calib.urdf',
}


def default_urdf(arm: str) -> Path:
    """Locate the installed SO-101 model and its sibling assets directory."""
    from ament_index_python.packages import get_package_share_directory

    path = Path(get_package_share_directory('so_arm_gazebo')) / 'so101' / _MODEL_FILES[arm]
    if not path.is_file():
        raise FileNotFoundError(
            f'SO-101 model missing: {path}. Rebuild with SO101_DESCRIPTION_DIR set to Simulation/SO101.'
        )
    return path


def joint_limits(urdf: Path) -> dict[str, tuple[float, float]]:
    """Read the six finite revolute position limits, in radians."""
    joints = {
        joint.attrib['name']: joint
        for joint in ElementTree.parse(urdf).getroot().findall('joint')
        if joint.attrib['type'] == 'revolute'
    }
    if set(joints) != set(JOINT_NAMES):
        raise ValueError(f'{urdf} must define the six SO-101 revolute joints')

    limits = {}
    for name in JOINT_NAMES:
        limit = joints[name].find('limit')
        if limit is None:
            raise ValueError(f'{urdf}: missing limits for {name}')
        lower, upper = float(limit.attrib['lower']), float(limit.attrib['upper'])
        if not (isfinite(lower) and isfinite(upper) and lower < upper):
            raise ValueError(f'{urdf}: invalid limits for {name}')
        limits[name] = lower, upper
    return limits
