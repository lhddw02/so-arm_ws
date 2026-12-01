"""Publish physical or demo SO-101 joint positions for one or both viewers."""

from so_arm_gazebo.so101_launch import mirror_launch


def generate_launch_description():
    return mirror_launch(source=True)
