# SO-ARM Gazebo pick and place

For the live SO-101 hardware mirror, see [SO-101 in Gazebo and Viser](#so-101-in-gazebo-and-viser) below.

A self-contained ROS 2 Humble workspace for the **SO100** model in this repository. It mounts the arm on a 0.60 m table, picks up an orange 20 mm cube, moves it to the green target, releases it, and checks the cube's final position.

For the separate joint-slider simulation with live transform matrices, coordinate frames, tool trajectory and Jacobian visualization, see [the forward-kinematics learning guide](FK_LEARNING.md). Launch it with `ros2 launch so_arm_gazebo fk_learning.launch.py` after sourcing the workspace.

The robot geometry and kinematic joint definitions come from `../Simulation/SO100/so100.urdf`; the mesh files are copied into the package, so the installed simulation does not depend on a path outside this workspace. The original model is unchanged.

The target system is **Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11**. This implementation uses Humble's `gazebo_ros2_control` integration. Gazebo Classic reached end of life in January 2025; this is a compatibility choice for the requested Humble environment. Modern Gazebo uses a different simulator integration. See the [official Humble integration documentation](https://control.ros.org/humble/doc/gazebo_ros2_control/doc/index.html).

## Simulation preview

![SO-101 mounted on top of the white box, with a bottle on each side in Gazebo](docs/simulation/p09-gazebo-box-mount.jpg)

The default SO-101 placement puts the base on the box lid in the [p09_014 reconstructed tabletop scene](#run-the-aoe-reconstruction-from-p09_014_rgbavi). See also the [SO100 cube transfer](#validation) and the [custom classroom scene](#use-and-add-shared-scenes).

## Install dependencies

Start with ROS 2 Humble already installed and its apt repository configured. On Ubuntu 22.04:

```bash
sudo apt update
sudo apt install \
  gazebo libgazebo-dev \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-robot-state-publisher ros-humble-xacro \
  python3-colcon-common-extensions python3-rosdep python3-yaml python3-pytest
```

Resolve the package's declared dependencies as well:

```bash
source /opt/ros/humble/setup.bash
cd /data/SO-ARM100/so-arm_ws
# Run sudo rosdep init once only if rosdep has never been initialized.
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
```

Adjust the workspace path if the repository is in another location. The workspace does not require downloading external Gazebo models; its world defines its own ground, sun, table, cube, and target.

## Build and run

Use a terminal with no active Conda environment. Humble's Python packages are built for the Ubuntu system Python. The explicit interpreter below also prevents Colcon/CMake from selecting a Conda Python:

```bash
source /opt/ros/humble/setup.bash
cd /data/SO-ARM100/so-arm_ws
/usr/bin/python3 /usr/bin/colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch so_arm_gazebo simulation.launch.py
```

One automatic cycle runs after the robot has spawned and all three controllers are active. Startup uses process results, service availability, and controller actions rather than fixed startup delays. A spawn/controller/demo failure reports the error and shuts down the launch. Successful completion leaves Gazebo open for inspection. Close the GUI or press `Ctrl+C` to stop.

Run the same scene without a GUI:

```bash
ros2 launch so_arm_gazebo simulation.launch.py gui:=false
```

Start the robot and controllers without the automatic cycle:

```bash
ros2 launch so_arm_gazebo simulation.launch.py demo:=false
```

In a second terminal, source both setup files and run the cycle manually:

```bash
source /opt/ros/humble/setup.bash
source /data/SO-ARM100/so-arm_ws/install/setup.bash
ros2 run so_arm_gazebo pick_and_place --ros-args \
  --params-file "$(ros2 pkg prefix --share so_arm_gazebo)/config/demo.yaml" \
  -p use_sim_time:=true
```

Restart the launch to restore the cube to its source position before another cycle. The demo expects the cube at that source position.

## Scene and control interface

All distances are metres and all revolute joint positions are **radians**, including the gripper. These values are URDF joint angles; they are not LeRobot motor percentages or calibrated hardware commands.

| Item | Configuration |
| --- | --- |
| Robot model name | `so100` |
| Base position in world | `(0, 0, 0.60)`; fixed to the world in the xacro |
| Table top | World `z = 0.60` |
| Cube | `pick_cube`, link `link`; side `0.020`, mass `0.020 kg` |
| Initial cube centre | `(0, -0.22, 0.61)` |
| Destination cube centre | `(0.11, -0.18, 0.61)` |
| Arm action | `/arm_controller/follow_joint_trajectory` |
| Gripper action | `/gripper_controller/follow_joint_trajectory` |
| Joint states | `/joint_states` |
| Object pose query | `/gazebo/get_entity_state` |
| Assisted grasp service | `/grasp/set_attached`, `std_srvs/srv/SetBool` |

The arm action joint order is `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`. The gripper action contains the single `gripper` joint. Both use `control_msgs/action/FollowJointTrajectory`. For example, when the automatic demo is disabled, open the jaw with:

```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: ['gripper'], points: [{positions: [0.55], time_from_start: {sec: 1}}]}}"
```

Check the controllers and object pose:

```bash
ros2 control list_controllers
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState \
  "{name: 'pick_cube', reference_frame: 'world'}"
```

The broadcaster, arm controller, and gripper controller should all be `active`. Keep Gazebo unpaused while executing motions or calling the grasp service.

## How the demonstration works

The demo moves through configured approach, pick, lift, transfer, place, and retreat joint targets. It opens the jaw, reaches the cube, closes the jaw, attaches, lifts, transfers, opens while held, releases, and retreats. It checks the cube during the lift and after settling on the table. `tool0` is the added tool centre point, 0.100 m along the gripper's local negative Y axis.

The grasp is deliberately assisted: the package's local Gazebo model plugin creates a temporary physical fixed joint when the cube is near the tool centre and the jaw is closed. The cube is held at its current relative pose; it is not teleported onto a predefined path. Both jaw visuals have no collision geometry, so their motion cannot push the cube before attachment. The arm's collision meshes remain active. Cube collision is disabled while held, then restored on release, when gravity and table contact determine its final pose. You can inspect the plugin in `src/so_arm_gazebo/src/grasp_plugin.cpp`.

This is a small simulation example with simplified collision bodies and simulated position control. It does not include MoveIt, obstacle-aware planning, realistic motor/force control, or validation of a friction-only grasp. It does not send commands to real hardware.

## Customize

| File | Purpose |
| --- | --- |
| `src/so_arm_gazebo/worlds/pick_place.world` | Table, cube, target and physics |
| `src/so_arm_gazebo/urdf/so100.urdf.xacro` | Robot, mounting, collision bodies, ros2_control and grasp plugin |
| `src/so_arm_gazebo/config/controllers.yaml` | Controller interfaces and trajectory tolerances |
| `src/so_arm_gazebo/config/demo.yaml` | Waypoints, timing, object targets and verification tolerances |
| `src/so_arm_gazebo/launch/simulation.launch.py` | Launch orchestration |

If you move the source or destination, update both the world and demo configuration and choose reachable joint waypoints. Changing the cube size also requires reviewing jaw clearance and tool-centre geometry. Rebuild after changing code or package metadata, and restart Gazebo after changing the world or xacro.

## Troubleshooting

- **`Package 'so_arm_gazebo' not found`:** source `/opt/ros/humble/setup.bash` and this workspace's `install/setup.bash` in that terminal.
- **Python import or CMake Python errors:** deactivate Conda, use `/usr/bin/python3` for Colcon, and rebuild with the system Python options shown above.
- **Plugin library cannot be loaded:** build the workspace and source its install setup. The package exports its plugin directory, and the launch adds the package's `lib` directory to `GAZEBO_PLUGIN_PATH`.
- **Controller timeout:** check earlier Gazebo logs for a URDF or `gazebo_ros2_control` error. Do not pause physics during startup.
- **Grasp rejected:** check the cube's pose, jaw angle, and configured waypoints. The plugin rejects attachment when the jaw is open or the cube is outside its tool-centre radius.
- **GUI fails on a remote machine:** use `gui:=false` for a headless simulation. The GUI needs a working graphics/display session.

## Validation

Verified on this machine with Ubuntu 22.04, ROS 2 Humble, and Gazebo Classic 11.10.2: the Colcon build passed, all 14 kinematics checks passed, and the complete headless pick-and-place cycle passed. The final cube centre was `(0.1100, -0.1800, 0.6099)` m, with zero reported linear speed. The demo and Gazebo shut down cleanly. GUI rendering was not exercised in this check.

| Cube lifted | Cube placed |
| --- | --- |
| ![SO100 holds the orange cube above the table](docs/simulation/so100-gazebo-cube-lift.jpg) | ![The orange cube rests on the green target after the SO100 releases it](docs/simulation/so100-gazebo-cube-target.jpg) |

Gazebo camera frames from the stock SO100 demo. A successful run lifts the cube clear of the table, then leaves it at rest on the green target.

Run the kinematic checks and a finite headless integration check after building:

```bash
source /opt/ros/humble/setup.bash
cd /data/SO-ARM100/so-arm_ws
source install/setup.bash
/usr/bin/python3 /usr/bin/colcon test --event-handlers console_direct+
/usr/bin/python3 /usr/bin/colcon test-result --verbose
/usr/bin/python3 scripts/smoke_test.py
```

The headless check reports success only after Gazebo verifies the cube's lift, destination, and rest state, then stops its own launch processes. Its log is `log/smoke_test/simulation.log`. By default it uses ROS domain 73 and Gazebo port 11375 to separate it from other simulations; existing environment settings take precedence.

## SO-101 in Gazebo and Viser

The mirror reads the six SO-101 motor encoders at 30 Hz and publishes joint targets in radians on `/so101/physical_joint_states`. In collision-enabled scenes, Gazebo simulates the arm and bodies and Viser displays the same simulated poses and contacts. A static obstacle can hold the simulated arm short of the requested angles. The `tabletop` and `empty` presets retain direct joint mirroring.

### Set up and launch the viewers

Use the ROS 2 Humble and Gazebo Classic packages listed above. This repository includes the SO-101 follower and leader models and the packaged scene assets. Create a Python 3.10 environment for Viser and the encoder SDK, then build the workspace from the root of your checkout.

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages "$HOME/.venvs/so101-mirror"
"$HOME/.venvs/so101-mirror/bin/python" -m pip install \
  'viser==1.0.27' 'feetech-servo-sdk==1.0.0' 'typing-extensions>=4.12'
PATH=/opt/ros/humble/bin:/usr/bin:/bin /usr/bin/python3 /usr/bin/colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

The launch selects this environment automatically, including from a terminal with LeRobot's Python 3.12 environment active. If you installed the dependencies in a different ROS-compatible Python environment, pass `python_executable:=/absolute/path/to/bin/python`. If the system Python cannot create a virtual environment, install `python3-venv` through apt.

Run the following in separate terminals after sourcing Humble and this workspace's `install/setup.bash` in each. Start Gazebo, Viser, or both. A single source supplies joint readings to every open viewer. With `demo:=true` it generates motion for all six joints without hardware.

```bash
# Joint source
ros2 launch so_arm_gazebo so101_source.launch.py demo:=true

# Gazebo
ros2 launch so_arm_gazebo so101_gazebo.launch.py scene:=p09_014

# Viser
ros2 launch so_arm_gazebo so101_viser.launch.py scene:=p09_014
```

Open [Viser](http://127.0.0.1:8080). Use `viser_port:=8081` on the Viser launch to change its port, or `gui:=false` on the Gazebo launch to run its server headlessly. The combined `so101_mirror.launch.py` still starts the source and both viewers when a single command is more convenient. It also accepts `scene:=demo_classroom`.

### Mirror the physical arm

Stop the demo source and close any other program using the SO-101 serial port. Power the encoder bus, find its serial device (for example with `ls /dev/serial/by-id/`), and use the LeRobot calibration JSON for **the same physical arm**. Replace only the source command with the live version below. The viewers can stay open.

```bash
PORT=/dev/ttyACM0  # Replace with your arm's serial device.
CALIBRATION=/path/to/your/follower-calibration.json
ros2 launch so_arm_gazebo so101_source.launch.py \
  port:="$PORT" calibration:="$CALIBRATION"
```

If the port opens but the servos do not reply, check the arm controller's separate motor power supply and the three-pin servo cable from the controller to the first motor. On a Waveshare controller board, both jumpers should be set to channel B (USB). See the [LeRobot SO-101 hardware setup](https://huggingface.co/docs/lerobot/v0.5.0/so101#2-set-the-motors-ids-and-baudrates).

For a physical leader, add `arm:=leader` to the source and each viewer, and use the leader's calibration file. The follower is selected by default. The bridge sends no target positions to the arm. If the servos are holding position and you want to hand-guide the arm, support it before adding `release_torque:=true` to the source launch. This option disables motor torque, so the arm can drop under its own weight. Torque stays released on exit.

The source checks the calibration file against the motor IDs and programmed homing offsets. The five arm joints use the midpoint of each saved encoder range as zero. The gripper uses its closed endpoint and the model's closed angle. All six use the encoder's angular scale, including when your arm travels beyond the nominal CAD limits. If a joint has a measured offset or runs in the opposite direction, add `zero_tick` (the encoder reading at the model's zero angle) or `direction` (`1` or `-1`) to that joint's entry in a copy of the calibration JSON and pass the copy to the launch.

For the `my_awesome_follower_arm` on this workstation, use [the mirror calibration](calibration/my_awesome_follower_arm_mirror.json). Its `wrist_roll` zero is `1023.5` ticks, which applies a +90° correction about the model's positive wrist-roll axis. Both viewers receive the corrected live angle.

```bash
ros2 launch so_arm_gazebo so101_mirror.launch.py scene:=p09_014 \
  port:=/dev/ttyACM0 \
  calibration:=/data/SO-ARM100/so-arm_ws/calibration/my_awesome_follower_arm_mirror.json
```

Viser shows each joint angle in degrees. The mirror retains its last target during serial interruptions. The joint source reports an error and exits after three seconds without a complete sample. Use `ros2 topic echo /so101/physical_joint_states` and `ros2 topic echo /so101/gazebo_joint_states` to check the input and Gazebo readback in radians.

The build uses the bundled [SO-101 descriptions](src/so_arm_gazebo/description/so101). To use a different model directory, add `-DSO101_DESCRIPTION_DIR=/path/to/Simulation/SO101` alongside the Python options in the Colcon build command.

### Use and add shared scenes

The workspace [scenes folder](scenes/) contains `tabletop` (the default), `empty`, and the collision-enabled presets `demo_classroom` and `p09_014`. Both viewers use the same scene file for geometry, placement, and camera framing. Use **Environment → Scene** to switch a running Viser view. For a collision scene, start Gazebo with the same `scene:=` value so Viser can display its simulation. Restart only Gazebo to select a different scene. The joint source stays connected.

![SO-101 on a white table beside a cube, a bottle, and a can in the custom classroom scene](docs/simulation/demo-classroom-gazebo.jpg)

The bundled `demo_classroom` scene in Gazebo. Select `scene:=demo_classroom` to load the same classroom geometry in either viewer. The table and all three props are fixed and can block the simulated arm on contact.

Put a JSON manifest at `scenes/my_lab.json` or `scenes/my_lab/scene.json`, and keep the meshes, materials, and textures alongside it. The workspace catalog picks up added files without a rebuild. Restart Viser to refresh its menu. Pass `scene:=my_lab` to either viewer, or give `scene:=` a full path to a manifest or mesh. A single OBJ, STL, or COLLADA DAE can be loaded directly and is placed at the origin. Use a manifest to position the arm, combine objects, and enable collisions.

For example, `scenes/my_lab/scene.json` could contain the following. Positions and sizes are in metres with Z up. Rotations use roll, pitch, and yaw in degrees. A mesh with an OBJ material file uses its textures when `rgba` is omitted.

```json
{
  "version": 1,
  "name": "My lab",
  "arm_pos_m": [0, 0, 0.60],
  "arm_rpy_deg": [0, 0, 0],
  "camera_pos_m": [0.70, -0.90, 1.15],
  "camera_target_m": [0, 0, 0.70],
  "objects": [
    {"name": "bench", "type": "box", "pos_m": [0, 0, 0.58], "size_m": [0.9, 0.7, 0.04], "rgba": [0.7, 0.6, 0.45, 1]},
    {"name": "fixture", "type": "mesh", "file": "assets/fixture.obj", "pos_m": [0.2, 0, 0.60], "rpy_deg": [0, 0, 90], "scale": 1}
  ]
}
```

Other primitive types are `sphere` with `radius_m` and `cylinder` with `size_m` as `[radius, height]`. Set `background_rgb` and `floor_rgba` for scene colors, or use `"floor_rgba": null` to hide the floor. Mesh scale can be a single positive number or three positive axis scales.

For physics, set `"physics": true` at the top level. Each object can supply a `collisions` list with the same mesh or primitive shape fields. Collider transforms are relative to the object. If `collisions` is omitted, its visual geometry also serves as the collider. Dynamic objects need `mass_kg` and `inertia_kg_m2` in `[ixx, iyy, izz, ixy, ixz, iyz]` order, about `com_m` in the object frame. Objects without a mass are fixed. Optional `friction` is applied to the contact surface.

### Run the AOE reconstruction from p09_014_rgb.avi

The imported [p09_014 preset](scenes/p09_014/scene.json) uses the finalized AOE physics export. It retains the fixed table and box contact surfaces and both movable bottles' calibrated starting poses, convex colliders, and masses. The importer computes the bottles' inertias from their collision hulls. Gazebo and Viser use the same box-top SO-101 mount, facing `bottle_1`.

```bash
ros2 launch so_arm_gazebo so101_mirror.launch.py scene:=p09_014 demo:=true
```

The demo nudges `bottle_1` from the elevated mount, lifts clear, and returns to its starting pose. [Viser](http://127.0.0.1:8080) displays the resulting motion and marks active contacts in red. To run the viewers independently, launch each with `scene:=p09_014` and use `so101_source.launch.py demo:=true demo_scene:=p09_014` for the source. You can also view contact pairs and points with `ros2 topic echo /so101/contacts`.

![Viser shows the SO-101 on the box lid and the first bottle lying on its side after the gripper nudge](docs/simulation/p09-viser-box-demo-result.png)

In one Gazebo replay, the first bottle tipped and its centre moved 12.5 cm from its settled position. The box held its pose and the arm returned to its starting angles.

To import another finalized AOE replay into the catalog, pass its `fixed` folder (with `physics_scene.usda` and `objects_snapshot.json`) and a new destination. Run this from the workspace root with OpenUSD, NumPy, SciPy, trimesh, Pillow and PyMeshLab available in your Python environment.

```bash
python src/so_arm_gazebo/scripts/import_aoe_scene /path/to/aoe/fixed scenes/my_aoe_scene
```

On the workstation where the reconstruction was created, the following environment has those tools.

```bash
cd /data/SO-ARM100/so-arm_ws
env -u LD_LIBRARY_PATH PYTHONPATH=/usr/lib/python3/dist-packages \
  /data/anaconda3/envs/bundlesdf_new/bin/python \
  src/so_arm_gazebo/scripts/import_aoe_scene /path/to/aoe/fixed scenes/my_aoe_scene
```

The importer accepts the AOE meter-scale, Z-up meshes and exported triangle or convex-hull colliders. Select the new scene with `scene:=my_aoe_scene`. Use `--arm-pos X Y Z` and `--arm-yaw YAW` at import to place the SO-101, or edit `arm_pos_m` and `arm_rpy_deg` in the resulting manifest.
