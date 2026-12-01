"""Run the SO-101 browser viewer with an independent joint source."""

from so_arm_gazebo.so101_launch import mirror_launch


def generate_launch_description():
    return mirror_launch(viser=True)
