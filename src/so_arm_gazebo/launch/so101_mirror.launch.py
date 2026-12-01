"""Start the SO-101 joint source plus Gazebo and the optional Viser viewer."""

from so_arm_gazebo.so101_launch import mirror_launch


def generate_launch_description():
    return mirror_launch(source=True, gazebo=True, viser=True)
