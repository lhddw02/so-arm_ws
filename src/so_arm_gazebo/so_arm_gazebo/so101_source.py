"""Read SO-101 encoder positions and publish one six-joint ROS sample."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time

from .so101_mirror import JOINT_NAMES, SOURCE_TOPIC, joint_limits


RADIANS_PER_TICK = math.tau / 4096
BAUD_RATE = 1_000_000
MODEL_NUMBER = 3
STS3215_MODEL = 777
HOMING_OFFSET = 31
TORQUE_ENABLE = 40
PRESENT_POSITION = 56
POSITION_SIZE = 2
READ_TIMEOUT_SECONDS = 3.0


@dataclass(frozen=True)
class JointCalibration:
    motor_id: int
    homing_offset: int
    zero_tick: float
    direction: int

    def angle(self, tick: int) -> float:
        angle = (tick - self.zero_tick) * self.direction * RADIANS_PER_TICK
        return math.remainder(angle, math.tau)


def load_calibration(path: Path, gripper_lower_limit: float) -> dict[str, JointCalibration]:
    """Load a LeRobot calibration, optionally with measured URDF zero ticks."""
    data = json.loads(path.expanduser().read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected a joint calibration object in {path}.")

    calibration = {}
    for name in JOINT_NAMES:
        entry = data.get(name)
        if not isinstance(entry, dict):
            raise ValueError(f"Missing calibration for {name} in {path}.")
        motor_id = entry.get("id")
        offset = entry.get("homing_offset")
        minimum = entry.get("range_min")
        maximum = entry.get("range_max")
        drive_mode = entry.get("drive_mode", 0)
        if type(motor_id) is not int or not 1 <= motor_id <= 253:
            raise ValueError(f"Invalid servo ID for {name}.")
        if type(offset) is not int or abs(offset) >= 2048:
            raise ValueError(f"Invalid homing_offset for {name}.")
        if type(minimum) is not int or type(maximum) is not int:
            raise ValueError(f"Expected integer range_min and range_max for {name}.")
        if not -32767 <= minimum < maximum <= 32767 or maximum - minimum >= 4096:
            raise ValueError(f"Invalid encoder range for {name}.")
        if drive_mode not in (0, 1):
            raise ValueError(f"Expected drive_mode to be 0 or 1 for {name}.")
        direction = entry.get("direction", -1 if drive_mode else 1)
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError(f"Expected direction to be +1 or -1 for {name}.")

        zero_tick = (minimum + maximum) / 2
        if name == "gripper":
            closed_tick = minimum if direction > 0 else maximum
            zero_tick = closed_tick - gripper_lower_limit / (direction * RADIANS_PER_TICK)
        zero_tick = entry.get("zero_tick", zero_tick)
        if type(zero_tick) not in (int, float) or not -65536 < zero_tick < 65536:
            raise ValueError(f"Expected a finite encoder zero_tick for {name}.")
        calibration[name] = JointCalibration(motor_id, offset, float(zero_tick), direction)

    if len({joint.motor_id for joint in calibration.values()}) != len(JOINT_NAMES):
        raise ValueError("The calibration contains duplicate motor IDs.")
    return calibration


def _signed_magnitude(value: int, sign_bit: int) -> int:
    sign_mask = 1 << sign_bit
    magnitude = value & (sign_mask - 1)
    return -magnitude if value & sign_mask else magnitude


class FeetechArm:
    def __init__(self, device: str, calibration: dict[str, JointCalibration]):
        try:
            import scservo_sdk as sdk
        except ImportError as exc:
            raise RuntimeError(
                "Install feetech-servo-sdk into the Python environment running ROS."
            ) from exc

        self.calibration = calibration
        self.motor_ids = [calibration[name].motor_id for name in JOINT_NAMES]
        self.device = device
        self.port = sdk.PortHandler(device)
        self.packet = sdk.PacketHandler(0)
        self.comm_success = sdk.COMM_SUCCESS

    def __enter__(self):
        try:
            if not self.port.setBaudRate(BAUD_RATE):
                raise OSError(f"Cannot open {self.device} at {BAUD_RATE} baud.")
            # Linux serial drivers may buffer a response for tens of milliseconds.
            self.port.setPacketTimeout = lambda length: self.port.setPacketTimeoutMillis(
                50.0 + (length + 3) * self.port.tx_time_per_byte
            )
            for attempt in range(3):
                try:
                    self.port.ser.reset_input_buffer()
                    self._check_servos()
                    break
                except OSError as exc:
                    if attempt == 2:
                        raise OSError(
                            f"Opened {self.device} but could not read the servo bus at {BAUD_RATE} baud. "
                            f"Check motor power, the servo cable and the selected USB port. {exc}"
                        ) from exc
                    time.sleep(0.15)
        except Exception:
            self.close()
            raise
        return self

    def __exit__(self, *exception):
        self.close()

    def close(self):
        if self.port.is_open:
            self.port.closePort()

    def _check_result(self, result: int, error: int, operation: str):
        if result != self.comm_success:
            raise OSError(f"{operation}. {self.packet.getTxRxResult(result)}")
        if error:
            message = self.packet.getRxPacketError(error) or f"Status byte {error:#04x}"
            raise OSError(f"{operation}. {message}")

    def _read_byte(self, motor_id: int, address: int, operation: str) -> int:
        data, result, error = self.packet.read1ByteTxRx(self.port, motor_id, address)
        self._check_result(result, error, f"{operation} on servo {motor_id}")
        return data

    def _read_word(self, motor_id: int, address: int, operation: str) -> int:
        data, result, error = self.packet.read2ByteTxRx(self.port, motor_id, address)
        self._check_result(result, error, f"{operation} on servo {motor_id}")
        return data

    def _check_servos(self):
        for name, joint in self.calibration.items():
            model = self._read_word(joint.motor_id, MODEL_NUMBER, "Reading model number")
            if model != STS3215_MODEL:
                raise ValueError(
                    f"Expected an STS3215 at ID {joint.motor_id} for {name}, found model {model}."
                )
            raw_offset = self._read_word(joint.motor_id, HOMING_OFFSET, "Reading homing offset")
            offset = _signed_magnitude(raw_offset, 11)
            if offset != joint.homing_offset:
                raise ValueError(
                    f"Homing offset for {name} is {offset} on the servo and {joint.homing_offset} "
                    "in the calibration file. Use the calibration matching this arm."
                )

    def torque_enabled(self) -> list[int]:
        return [
            motor_id for motor_id in self.motor_ids
            if self._read_byte(motor_id, TORQUE_ENABLE, "Reading torque state")
        ]

    def release_torque(self):
        parameters = [byte for motor_id in self.motor_ids for byte in (motor_id, 0)]
        result = self.packet.syncWriteTxOnly(self.port, TORQUE_ENABLE, 1, parameters, len(parameters))
        self._check_result(result, 0, "Releasing servo torque")
        remaining = self.torque_enabled()
        if remaining:
            raise OSError(f"Could not confirm torque release for servo IDs {remaining}.")

    def read_angles(self) -> list[float]:
        # One broadcast read produces a round of replies for all six positions.
        try:
            self.port.ser.reset_input_buffer()
            result = self.packet.syncReadTx(
                self.port, PRESENT_POSITION, POSITION_SIZE, self.motor_ids, len(self.motor_ids)
            )
            self._check_result(result, 0, "Requesting encoder positions")

            angles = []
            for name, motor_id in zip(JOINT_NAMES, self.motor_ids):
                data, result, error = self.packet.readRx(self.port, motor_id, POSITION_SIZE)
                self._check_result(result, error, f"Reading encoder position for {name}")
                if len(data) != POSITION_SIZE:
                    raise OSError(f"Incomplete encoder reply for {name}.")
                tick = _signed_magnitude(int.from_bytes(bytes(data), "little"), 15)
                angles.append(self.calibration[name].angle(tick))
            return angles
        finally:
            self.port.is_using = False


def demo_angles(limits: dict[str, tuple[float, float]], elapsed: float) -> list[float]:
    angles = []
    for index, name in enumerate(JOINT_NAMES):
        lower, upper = limits[name]
        center = (lower + upper) / 2
        travel = 0.2 * (upper - lower)
        angles.append(center + travel * math.sin(0.8 * elapsed + index * 0.45))
    return angles


def _trajectory_angles(waypoints, elapsed: float) -> list[float]:
    """Evaluate a scene demo, preserving the final target once it finishes."""
    for (start, first), (end, second) in zip(waypoints, waypoints[1:]):
        if elapsed < end:
            fraction = (elapsed - start) / (end - start)
            blend = fraction * fraction * (3.0 - 2.0 * fraction)
            return [a + blend * (b - a) for a, b in zip(first, second)]
    return list(waypoints[-1][1])


def _run_publisher(node, read_angles, interval: float, limits):
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import JointState
    import rclpy

    publisher = node.create_publisher(JointState, SOURCE_TOPIC, 1)
    logger = node.get_logger()
    last_sample_at = time.monotonic()
    unavailable = False
    outside_limits = set()

    def publish_sample():
        nonlocal last_sample_at, unavailable
        try:
            positions = read_angles()
        except OSError as exc:
            if time.monotonic() - last_sample_at >= READ_TIMEOUT_SECONDS:
                raise RuntimeError(f"Encoder readings failed for {READ_TIMEOUT_SECONDS:g} seconds. {exc}") from exc
            if not unavailable:
                logger.warning(f"Encoder sample unavailable. Viewers will hold the last pose. {exc}")
                unavailable = True
            return

        if unavailable:
            logger.info("Encoder readings resumed.")
            unavailable = False
        last_sample_at = time.monotonic()
        for name, angle in zip(JOINT_NAMES, positions):
            lower, upper = limits[name]
            if (angle < lower - 0.035 or angle > upper + 0.035) and name not in outside_limits:
                logger.warning(f"{name} is outside the nominal model limits. Mirroring the measured angle.")
                outside_limits.add(name)

        message = JointState()
        message.header.stamp = node.get_clock().now().to_msg()
        message.name = list(JOINT_NAMES)
        message.position = positions
        publisher.publish(message)

    timer = node.create_timer(interval, publish_sample)
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_timer(timer)


def main(argv=None) -> int:
    import rclpy
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", required=True, type=Path, help="SO-101 model used by both viewers")
    parser.add_argument("--demo", action="store_true", help="Generate joint motion without hardware")
    parser.add_argument("--demo-scene", help="Use the optional recorded joint targets in this scene")
    parser.add_argument("--port", help="USB serial device for the physical SO-101")
    parser.add_argument("--calibration", type=Path, help="LeRobot calibration JSON for this arm")
    parser.add_argument(
        "--release-torque", action="store_true",
        help="Release servo torque for hand-guiding. Support the arm before starting.",
    )
    parser.add_argument("--hz", default=30.0, type=float, help="Target publishing rate (default 30 Hz)")
    ros_argv = sys.argv if argv is None else [sys.argv[0], *argv]
    args = parser.parse_args(remove_ros_args(args=ros_argv)[1:])
    if not 0.1 <= args.hz <= 1000:
        parser.error("--hz must be between 0.1 and 1000")
    if args.demo and (args.port or args.calibration or args.release_torque):
        parser.error("--demo does not take hardware arguments")
    if args.demo_scene and not args.demo:
        parser.error("--demo-scene requires --demo")
    if not args.demo and (not args.port or not args.calibration):
        parser.error("live mirroring requires --port and --calibration")

    try:
        limits = joint_limits(args.urdf.expanduser())
        rclpy.init(args=ros_argv)
        node = rclpy.create_node("so101_joint_source")
        try:
            if args.demo:
                from .so101_scene import load_scene

                waypoints = load_scene(args.demo_scene).demo_trajectory if args.demo_scene else ()
                start = time.monotonic()

                def read_demo():
                    elapsed = time.monotonic() - start
                    if waypoints:
                        return _trajectory_angles(waypoints, elapsed)
                    return demo_angles(limits, elapsed)

                _run_publisher(node, read_demo, 1 / args.hz, limits)
            else:
                calibration = load_calibration(args.calibration, limits["gripper"][0])
                with FeetechArm(args.port, calibration) as arm:
                    if args.release_torque:
                        node.get_logger().warning("Releasing torque. Support the physical arm.")
                        arm.release_torque()
                    elif arm.torque_enabled():
                        node.get_logger().warning("Servo torque is enabled. Avoid forcing the joints by hand.")
                    _run_publisher(node, arm.read_angles, 1 / args.hz, limits)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"SO-101 joint source: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
