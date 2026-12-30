"""Exercise the actual bridge with isolated ROS, fake FC TCP and a gimbal PTY."""

import math
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import time

import pytest
import rclpy
import yaml
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node, NodeNameNonExistentError
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Vector3
from quadrotor_msgs.msg import GimbalCommand
from mavros_msgs.msg import RCIn
from std_msgs.msg import Bool, Float32MultiArray, Header, Int8, String
from vision_msgs.msg import Detection2D

from gimbal_pysim_test import build_reply, parse_ctrl
from sitl_odometry_test import encode, shutdown


@pytest.mark.parametrize("airsim_preview", [False, True])
def test_rc_pulse_starts_and_stops_mission_only(tmp_path, monkeypatch, airsim_preview):
    """AUX4 pulse semantics: a >=0.5 s hold publishes MISSION when vision is
    locked (or was locked within the last second: TRACKING_HOLDOVER_S covers
    the tracker's lost -> re-initialize gap) and no mission runs, DISMISS while
    a mission runs (interception is cancelled, the tracker keeps running), and
    nothing without a lock - the tracker start/stop stays with the arm edges. A
    refused pulse is not consumed: it is re-attempted every 0.5 s while the
    channel stays high (both since 2026-11-09, "MISSION trigger no longer lost
    to tracker re-init gaps"). MISSION/DISMISS also drive the OFFBOARD/MANUAL
    custom-link request (log-verified linkage). AirSim adds disarmed preview:
    ON only, never MISSION, even with a lock."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    context = Context()
    rclpy.init(context=context)
    node = Node("rc_pulse_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    triggers = []
    node.create_subscription(Header, "/fpv/tracker_trigger",
                             lambda m: triggers.append(m.frame_id), 10)
    rc_in = []
    node.create_subscription(RCIn, "/mavros/rc/in", lambda m: rc_in.append(m.rssi),
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    tracker_pub = node.create_publisher(Int8, "/fpv/tracker_state", 1)
    mission_pub = node.create_publisher(Bool, "/fpv/mission_state", 1)
    process = connection = physics = None
    locked = mission = False
    rc_trigger = 1000  # AUX4 idle level (the latch resets only below 1100)
    armed = not airsim_preview
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            extra = []
            if airsim_preview:
                with socket.socket() as port:
                    port.bind(("127.0.0.1", 0))
                    relay_port = port.getsockname()[1]
                extra = ["-p", "airsim.enabled:=true", "-p", "airsim.gimbal_enabled:=false",
                         "-p", "baro_compensation:=false",
                         "-p", f"airsim.link_port:={relay_port}"]
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
                "-p", "channel_trigger:=7",
                *extra,
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)
            if airsim_preview:
                physics = socket.create_connection(("127.0.0.1", relay_port), timeout=5)
                physics.setblocking(False)

            def pump(duration):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    timestamp = round(time.monotonic() * 1e6) & 0xffffffff
                    channels = [1000] * 16
                    channels[7] = rc_trigger
                    connection.sendall(encode(0x11, struct.pack(
                        "<IIih16HB", timestamp, 101325, 200, 2000, *channels, 87)))
                    connection.sendall(encode(0x12, struct.pack(
                        "<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, 0, int(armed))))
                    tracker_pub.publish(Int8(data=2 if locked else 0))
                    mission_pub.publish(Bool(data=mission))
                    try:
                        connection.recv(4096)
                    except BlockingIOError:
                        pass
                    if physics is not None:
                        try:
                            physics.recv(4096)
                        except BlockingIOError:
                            pass
                    executor.spin_once(timeout_sec=.005)
                    time.sleep(.005)

            def wait_for(predicate):
                deadline = time.monotonic() + 5
                while not predicate():
                    assert time.monotonic() < deadline, \
                        f"triggers={triggers}\n{log_path.read_text()}"
                    pump(.03)

            wait_for(lambda: tracker_pub.get_subscription_count() > 0
                     and mission_pub.get_subscription_count() > 0)
            pump(.2)
            triggers.clear()  # Ignore the armed-edge ON in the non-preview case.
            if airsim_preview:
                # A disarmed RC pulse starts vision only, even with a lock.
                rc_trigger = 2000
                wait_for(lambda: triggers == ["ON"])
                locked = True
                rc_trigger = 1000
                pump(.2)
                rc_trigger = 2000
                wait_for(lambda: triggers == ["ON", "ON"])
                assert "requesting custom-link OFFBOARD" not in log_path.read_text()
                armed = True
                rc_trigger = 1000
                wait_for(lambda: triggers == ["ON", "ON", "ON"])  # Real arm edge.
                # Vision-lock holdover: armed and idle, a pulse right after the lock
                # drops still starts a MISSION (the tracker's lost -> re-initialize
                # gap is 0.3-0.7 s; TRACKING_HOLDOVER_S is 1.0 s).
                locked = False
                rc_trigger = 2000
                wait_for(lambda: triggers == ["ON", "ON", "ON", "MISSION"])
                assert "requesting custom-link OFFBOARD" in log_path.read_text()
                rc_trigger = 1000
                pump(1.5)  # release the latch; let the holdover since the last lock expire
                triggers.clear()
            # No lock (and none within the last second): the pulse is refused (tracker
            # on/off is the arm edge's job), and the refusal does not consume it.
            rc_trigger = 2000
            pump(.9)
            assert triggers == []
            assert "Trigger pulse ignored" in log_path.read_text()
            # The lock returning during the same sustained pulse: re-attempted every
            # 0.5 s, so the MISSION follows without a new pulse, and requests OFFBOARD.
            locked = True
            wait_for(lambda: triggers == ["MISSION"])
            assert "requesting custom-link OFFBOARD" in log_path.read_text()
            # The medium frames carry rssi 87; it must flow through to RCIn.
            assert rc_in and rc_in[-1] == 87, f"rc_in rssi={rc_in[-3:]}"

            # Mission running: a NEW pulse (the release below 1100 us resets the
            # one-shot latch) dismisses it and requests MANUAL (OFF and DISMISS
            # share the bridge's release handling).
            mission = True
            rc_trigger = 1000
            pump(.3)
            rc_trigger = 2000
            wait_for(lambda: triggers == ["MISSION", "DISMISS"])
            assert "Tracker OFF: requesting custom-link MANUAL" in log_path.read_text()
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        if physics is not None:
            physics.close()
        server.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_armed_edge_publishes_tracker_trigger(tmp_path, monkeypatch):
    """0x12 STATUS_ARMED rising edge -> /fpv/tracker_trigger ON (tracker start),
    falling edge -> OFF (tracker + interceptor stop); exactly one frame per
    edge, none while the state is held."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    context = Context()
    rclpy.init(context=context)
    node = Node("armed_edge_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    triggers = []
    node.create_subscription(Header, "/fpv/tracker_trigger",
                             lambda m: triggers.append(m.frame_id), 10)
    process = connection = None
    armed = False
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)

            def pump(duration):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    timestamp = round(time.monotonic() * 1e6) & 0xffffffff
                    connection.sendall(encode(0x12, struct.pack(
                        "<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, 0, int(armed))))
                    try:
                        connection.recv(4096)
                    except BlockingIOError:
                        pass
                    executor.spin_once(timeout_sec=.005)
                    time.sleep(.005)

            def wait_for(predicate):
                deadline = time.monotonic() + 5
                while not predicate():
                    assert time.monotonic() < deadline, \
                        f"triggers={triggers}\n{log_path.read_text()}"
                    pump(.03)

            pump(.2)  # disarmed 0x12 stream must not trigger anything
            assert triggers == []
            armed = True
            wait_for(lambda: triggers == ["ON"])
            pump(.2)  # armed held: edge-triggered, still exactly one ON
            assert triggers == ["ON"]
            armed = False
            wait_for(lambda: triggers == ["ON", "OFF"])
            pump(.2)  # disarmed held: no further frames
            assert triggers == ["ON", "OFF"]
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        server.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


# The camera the boxes of these tests are measured in: the AirSim camera "0", 72 deg horizontal
# FoV over 1536 px, centre (768, 480).
FOCAL = 768.0 / math.tan(math.radians(36.0))
# A gimbal that tracks a target needs the camera intrinsics of the tracker's images - the node
# derives the target LOS from the box centre in px. They are drone_interceptor's camera.*
# parameters (width_px / height_px / fov_deg, or the intrinsics matrix); without a valid source
# the node refuses to start. These are the AirSim camera "0": fx = fy = FOCAL, centre (768, 480),
# which target_box() assumes. The nodes run without a parameter file here, and the declared
# default leaves the intrinsics unset, so every launch with a tracking gimbal passes CAMERA_ARGS.
CAMERA_ARGS = ["-p", "camera.width_px:=1536", "-p", "camera.height_px:=960", "-p", "camera.fov_deg:=72.0"]


def test_companion_steps_aside_while_fc_flies_itself(tmp_path, monkeypatch):
    """0x12 reports AUTOPILOT (one-key return / flight plan) while armed: the bridge starts no
    mission over it (RC pulse and MISSION trigger alike), withdraws its OFFBOARD request,
    drops the guidance command it had cached and caches no new one. Once the FC is back on
    manual modes a pulse starts a mission as usual.

    A mission begun during a return only became actuator output at the moment the FC handed
    control back - the pilot cancelling the return found the aircraft handed to a guidance
    that had been flying blind since the return started."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    from cli_service_test import FakeFc
    from quadrotor_msgs.msg import ControlCommand

    AUTOPILOT, OFFBOARD = 1 << 12, 1 << 13
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    context = Context()
    rclpy.init(context=context)
    node = Node("fc_autonomous_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    triggers = []
    node.create_subscription(Header, "/fpv/tracker_trigger",
                             lambda m: triggers.append(m.frame_id), 10)
    tracker_pub = node.create_publisher(Int8, "/fpv/tracker_state", 1)
    mission_pub = node.create_publisher(Bool, "/fpv/mission_state", 1)
    mission_frame_pub = node.create_publisher(Header, "/fpv/tracker_trigger", 10)
    command_pub = node.create_publisher(ControlCommand, "/fpv/control_command_raw",
                                        QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    process = connection = None
    fc = FakeFc(None)
    rc_trigger = 1000  # AUX4 idle level (the latch resets only below 1100)
    mode_flags = OFFBOARD
    guiding = True     # the guidance keeps publishing its (last) command, as it does until dismissed
    mission = True     # ... and reports mission_state true until the DISMISS reaches it
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
                "-p", "channel_trigger:=7",
                # the launch file's remapping: the guidance publishes on /fpv
                "-r", "~/control_command_raw:=/fpv/control_command_raw",
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)
            fc.connection = connection

            def pump(duration):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    timestamp = round(time.monotonic() * 1e6) & 0xffffffff
                    channels = [1000] * 16
                    channels[7] = rc_trigger
                    connection.sendall(encode(0x11, struct.pack(
                        "<IIih16HB", timestamp, 101325, 200, 2000, *channels, 87)))
                    connection.sendall(encode(0x12, struct.pack(
                        "<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                        0, 0, 0, 0, 0, mode_flags, 1)))
                    tracker_pub.publish(Int8(data=2))   # locked throughout
                    mission_pub.publish(Bool(data=mission))
                    if guiding:
                        command_pub.publish(ControlCommand(
                            armed=True, control_mode=ControlCommand.BODY_RATES,
                            collective_thrust=0.6))
                    fc.pump()
                    executor.spin_once(timeout_sec=.005)
                    time.sleep(.005)

            def wait_for(predicate):
                deadline = time.monotonic() + 5
                while not predicate():
                    assert time.monotonic() < deadline, \
                        f"triggers={triggers}\n{log_path.read_text()}"
                    pump(.03)

            wait_for(lambda: tracker_pub.get_subscription_count() > 0
                     and mission_pub.get_subscription_count() > 0
                     and command_pub.get_subscription_count() > 0)
            # In OFFBOARD, the guidance's command (throttle 0.6, after the output ramp)
            # is on the wire.
            wait_for(lambda: any(c[4] >= 1590 for c in fc.controls))

            # The pilot selects one-key return: OFFBOARD gives way to AUTOPILOT.
            mode_flags = AUTOPILOT
            wait_for(lambda: "DISMISS" in triggers)
            mission = False   # the guidance has stopped: it reports mission_state false
            fc.controls.clear()
            pump(.6)
            assert all(c[4] < 1500 for c in fc.controls), \
                f"guidance throttle still streamed under the return: {[c[4] for c in fc.controls]}"
            assert "FC is flying itself" in log_path.read_text()

            # A trigger pulse while the FC flies itself starts nothing, and is consumed.
            rc_trigger = 2000
            pump(.9)
            assert "MISSION" not in triggers, triggers
            assert "Trigger pulse ignored: the FC is flying itself" in log_path.read_text()
            # Nor does a MISSION trigger frame from anywhere else.
            mission_frame_pub.publish(Header(frame_id="MISSION"))
            pump(.3)
            assert "MISSION refused: the FC is flying itself" in log_path.read_text()
            assert "requesting custom-link OFFBOARD" not in log_path.read_text()
            rc_trigger = 1000
            pump(.3)

            # The FC is back on its pilot's modes: a pulse starts a mission as before.
            mode_flags = 0
            guiding = False
            pump(1.5)   # release the latch; the lock holdover needs no refresh
            triggers.clear()
            rc_trigger = 2000
            wait_for(lambda: triggers == ["MISSION"])
            assert "requesting custom-link OFFBOARD" in log_path.read_text()
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        server.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def target_box(pitch, yaw):
    """A Detection2D whose centre is the given line of sight (rad; camera FLU: pitch down, yaw left).
    The node derives the LOS from the box itself and the camera attitude it publishes on
    /fpv/gimbal (the sample nearest to the box's stamp): no /fpv/target_los is involved."""
    message = Detection2D()
    message.bbox.center.position.x = 768.0 - FOCAL * math.tan(yaw)
    message.bbox.center.position.y = 480.0 + FOCAL * math.tan(pitch)
    message.bbox.size_x = message.bbox.size_y = 40.0
    return message


def test_actual_node_modes_and_bbox_subscription(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    context = Context()
    rclpy.init(context=context)
    node = Node("gimbal_node_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    modes = []
    node.create_subscription(String, "/fpv/gimbal_mode", lambda msg: modes.append(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mission_pub = node.create_publisher(Bool, "/fpv/mission_state", 1)
    trigger_pub = node.create_publisher(Header, "/fpv/tracker_trigger", 10)
    bbox_pub = node.create_publisher(Detection2D, "/fpv/target_bbox", 10)
    process = connection = None
    armed = offboard = mission = False
    buffer = bytearray()
    controls = []
    start = time.monotonic()
    last_sent_los = 0
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
                "-p", f"gimbal_port:={os.ttyname(slave)}",
                "-p", "gimbal.model:=C20S", "-p", "gimbal.pitch_hold:=12.0",
                "-p", "gimbal.pitch_aim:=55.0",
                # 本用例考察模式选择器/LOS 语义, 关闭启动回中 (专用用例覆盖)
                "-p", "gimbal.home_on_connect:=false",
                "-p", "baro_compensation:=false",
                *CAMERA_ARGS,
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)

            def pump(duration, los=None, frame="camera_frame", age=0.0, fixed_stamp=None):
                nonlocal last_sent_los
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    timestamp = round((time.monotonic() - start) * 1e6) & 0xffffffff
                    # A full 24-byte fast frame (the node drops shorter ones) with a level attitude
                    # (w = 16384): only then does it compose and publish the camera attitude on
                    # /fpv/gimbal, which it reads back for every box.
                    connection.sendall(encode(0x10, struct.pack("<I10h", timestamp, 0, 0, 0, 0, 0, 1000, 16384, 0, 0, 0)))
                    connection.sendall(encode(0x11, struct.pack("<IIih16HB", timestamp, 101325, 200, 2000, *([1500] * 16), 87)))
                    connection.sendall(encode(0x12, struct.pack("<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                                                              0, 0, 0, 0, 0, (1 << 13) if offboard else 0, int(armed))))
                    mission_pub.publish(Bool(data=mission))
                    if los is not None:
                        message = target_box(*los)
                        last_sent_los = (node.get_clock().now().nanoseconds - round(age * 1e9)
                                         if fixed_stamp is None else fixed_stamp)
                        message.header.stamp = Time(nanoseconds=last_sent_los).to_msg()
                        message.header.frame_id = frame
                        bbox_pub.publish(message)
                    try:
                        connection.recv(4096)
                    except BlockingIOError:
                        pass
                    try:
                        buffer.extend(os.read(master, 4096))
                    except BlockingIOError:
                        pass
                    while len(buffer) >= 40:
                        if buffer[:2] != b"\xa9\x5b":
                            del buffer[0]
                            continue
                        packet = parse_ctrl(bytes(buffer[:40]), time.monotonic() - start)
                        del buffer[:40]
                        controls.append(packet)
                        os.write(master, build_reply(cam0=0))
                    executor.spin_once(timeout_sec=.005)
                    time.sleep(.005)

            def wait_for(predicate):
                deadline = time.monotonic() + 3
                while not predicate():
                    assert time.monotonic() < deadline, f"Timed out; modes={modes}\n{log_path.read_text()}"
                    pump(.03)

            wait_for(lambda: modes and modes[-1] == "AIM" and mission_pub.get_subscription_count() > 0)
            assert "Camera intrinsics (fov_deg): fx=1057.1 fy=1057.1 cx=768.0 cy=480.0 (1536x960)" in log_path.read_text()
            armed = True
            pump(2.4)
            assert modes[-1] == "AIM"
            assert controls[-1].wk_mode == [1, 1, 1]
            assert controls[-1].op_type == [2, 2, 2]
            assert controls[-1].op_value[0] == controls[-1].op_value[2] == 0
            assert 0 < controls[-1].op_value[1] <= 1500, controls[-1].op_value[1]
            assert "AIM requested" not in log_path.read_text()
            mission = offboard = True
            wait_for(lambda: modes[-1] == "MISSION")
            pump(.2, (.4, .2))
            assert controls[-1].wk_mode == [1, 1, 1]
            assert controls[-1].op_type == [2, 2, 2]
            assert -300 <= controls[-1].op_value[1] < 0
            assert controls[-1].op_value[0] == controls[-1].op_value[2] == 0
            pump(1.2, (0.0, 0.0))
            assert abs(controls[-1].op_value[1]) <= 1, "HORIZON pitch_hold leaked into centered MISSION"
            pump(1.2, (.4, .2), age=2)
            assert abs(controls[-1].op_value[1]) <= 1
            assert "Rejecting target box" in log_path.read_text()
            pump(.2, (.4, .2))
            assert controls[-1].op_value[1] < 0
            repeated_stamp = last_sent_los
            pump(1.2, (.4, .2), fixed_stamp=repeated_stamp)
            assert abs(controls[-1].op_value[1]) <= 1, "repeated timestamps kept motion alive"
            pump(.2, (.4, .2))
            assert controls[-1].op_value[1] < 0
            pump(1.2, (.4, .2), frame="")   # no frame: the trackers' empty detection (target lost)
            assert abs(controls[-1].op_value[1]) <= 1, "a target-loss detection kept motion alive"
            offboard = False
            wait_for(lambda: modes[-1] == "HORIZON")
            pump(2.0)
            assert controls[-1].op_type[1] == 0 and abs(controls[-1].op_value[1] - 1200) <= 1
            offboard = True
            pump(.15)
            assert modes[-1] == "HORIZON", "stale mission resumed after manual takeover"
            mission = False
            pump(.15)
            mission = True
            wait_for(lambda: modes[-1] == "MISSION")
            trigger_pub.publish(Header(frame_id="OFF"))
            wait_for(lambda: modes[-1] == "HORIZON")
            mission = offboard = False
            pump(.1)
            trigger_pub.publish(Header(frame_id="ON"))
            wait_for(lambda: modes[-1] == "AIM")
            assert modes.count("MISSION") == 2
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        server.close()
        os.close(master)
        os.close(slave)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_tracking_gimbal_needs_valid_camera_intrinsics(tmp_path, monkeypatch):
    """camera.width_px / height_px / fov_deg / intrinsics are drone_interceptor's parameters and
    rules (apm_bridge/include/camera_intrinsics.h). For a gimbal that tracks a target exactly one
    source must be valid: the node refuses to start otherwise, and with both set the intrinsics
    matrix is used and says so."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    link_port = server.getsockname()[1]
    server.close()   # only to pick a free port: this test never connects a flight controller
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    refused = [
        ("nothing_set", [],
         "camera intrinsics unresolved: set camera.fov_deg to a horizontal FOV in (0,180) or "
         "camera.intrinsics to the 9-element row-major K matrix"),
        ("fov_out_of_range", ["-p", "camera.fov_deg:=180.0"],
         "camera intrinsics unresolved"),
        ("matrix_with_eight_entries",
         ["-p", "camera.width_px:=960", "-p", "camera.height_px:=960",
          "-p", "camera.intrinsics:=[1000.0, 0.0, 480.0, 0.0, 1000.0, 480.0, 0.0, 0.0]"],
         "camera.intrinsics must be the 9-element row-major K matrix"),
        ("principal_point_outside_the_image",
         ["-p", "camera.width_px:=640", "-p", "camera.height_px:=480",
          "-p", "camera.intrinsics:=[1000.0, 0.0, 700.0, 0.0, 1000.0, 480.0, 0.0, 0.0, 1.0]"],
         "camera.intrinsics cx/cy must be finite and inside the image"),
        ("nonpositive_focal",
         ["-p", "camera.intrinsics:=[0.0, 0.0, 480.0, 0.0, 1000.0, 240.0, 0.0, 0.0, 1.0]"],
         "camera.intrinsics fx/fy must be finite and positive"),
        ("image_size_zero", ["-p", "camera.width_px:=0", "-p", "camera.fov_deg:=72.0"],
         "camera.width_px and camera.height_px must be positive"),
    ]
    try:
        for name, camera, text in refused:
            log_path = tmp_path / f"{name}.log"
            with log_path.open("w") as log:
                process = subprocess.Popen([
                    str(binary), "--ros-args", "-p", "link.transport:=tcp",
                    "-p", f"link.tcp_port:={link_port}",
                    "-p", f"gimbal_port:={os.ttyname(slave)}", "-p", "gimbal.model:=C20S",
                    *camera,
                ], stdout=log, stderr=subprocess.STDOUT)
                try:
                    code = process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    pytest.fail(f"{name}: the node started although its camera intrinsics are invalid")
            assert code != 0, f"{name}: exit code {code}"
            log = log_path.read_text()
            assert text in log, f"{name}: the log does not say why:\n{log}"

        # Both sources set: the matrix wins, and the node starts and says what it uses.
        log_path = tmp_path / "both_set.log"
        process = None
        try:
            with log_path.open("w") as log:
                process = subprocess.Popen([
                    str(binary), "--ros-args", "-p", "link.transport:=tcp",
                    "-p", f"link.tcp_port:={link_port}",
                    "-p", f"gimbal_port:={os.ttyname(slave)}", "-p", "gimbal.model:=C20S",
                    "-p", "camera.width_px:=960", "-p", "camera.height_px:=960",
                    "-p", "camera.fov_deg:=72.0",
                    "-p", "camera.intrinsics:=[1098.3981693, 0.0, 480.0, 0.0, 1098.3981693, 480.0, 0.0, 0.0, 1.0]",
                ], stdout=log, stderr=subprocess.STDOUT)
                deadline = time.monotonic() + 5
                while "Camera intrinsics (intrinsics matrix)" not in log_path.read_text():
                    assert process.poll() is None, log_path.read_text()
                    assert time.monotonic() < deadline, log_path.read_text()
                    time.sleep(.05)
        finally:
            shutdown(process)
        log = log_path.read_text()
        assert "camera.intrinsics set -> overriding camera.fov_deg=72.0" in log
        assert "Camera intrinsics (intrinsics matrix): fx=1098.4 fy=1098.4 cx=480.0 cy=480.0 (960x960)" in log
    finally:
        os.close(master)
        os.close(slave)


def _pitch_command_after_a_box_jump(tmp_path, monkeypatch, marked):
    """One bridge with a serial gimbal on a pty, in MISSION, fed boxes whose line of sight moves at
    a constant 0.3 rad/s in pitch and once jumps by 0.12 rad. -> [(seconds since the jump, pitch
    rate command, 0.1 deg/s)] for every gimbal command after the jump.

    The P gain is lowered to 0.2 so that the command shows the rate feed-forward: a box jump is
    not target motion, so the line-of-sight rate must start over at zero for it (the tracker marks
    such a box, Detection2D.id = "reanchored"); without the mark the jump passes through the rate
    filter as a burst that starts at 1.2 rad/s and decays with the 0.12 s filter."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    context = Context()
    rclpy.init(context=context)
    node = Node("gimbal_reanchor_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    modes = []
    node.create_subscription(String, "/fpv/gimbal_mode", lambda msg: modes.append(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mission_pub = node.create_publisher(Bool, "/fpv/mission_state", 1)
    bbox_pub = node.create_publisher(Detection2D, "/fpv/target_bbox", 10)
    process = connection = None
    buffer = bytearray()
    after_jump = []
    start = time.monotonic()
    ramp_start = jump_at = None
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
                "-p", f"gimbal_port:={os.ttyname(slave)}",
                "-p", "gimbal.model:=C20S", "-p", "gimbal.home_on_connect:=false",
                "-p", "gimbal.tracking_gain:=0.2", "-p", "baro_compensation:=false",
                *CAMERA_ARGS,
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)

            def step(box=None, mark=False):
                nonlocal jump_at
                assert process.poll() is None, log_path.read_text()
                timestamp = round((time.monotonic() - start) * 1e6) & 0xffffffff
                connection.sendall(encode(0x10, struct.pack("<I10h", timestamp, 0, 0, 0, 0, 0, 1000, 16384, 0, 0, 0)))
                connection.sendall(encode(0x11, struct.pack("<IIih16HB", timestamp, 101325, 200, 2000, *([1500] * 16), 87)))
                connection.sendall(encode(0x12, struct.pack("<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                                                              0, 0, 0, 0, 0, 1 << 13, 1)))
                mission_pub.publish(Bool(data=True))
                if box is not None:
                    message = target_box(box, 0.0)
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.header.frame_id = "camera_frame"
                    if mark:
                        message.id = "reanchored"
                    bbox_pub.publish(message)
                try:
                    buffer.extend(os.read(master, 4096))
                except BlockingIOError:
                    pass
                while len(buffer) >= 40:
                    if buffer[:2] != b"\xa9\x5b":
                        del buffer[0]
                        continue
                    packet = parse_ctrl(bytes(buffer[:40]), time.monotonic() - start)
                    del buffer[:40]
                    os.write(master, build_reply(cam0=0))
                    if jump_at is not None:
                        after_jump.append((time.monotonic() - jump_at, packet.op_value[1]))
                executor.spin_once(timeout_sec=.002)
                time.sleep(.004)

            deadline = time.monotonic() + 3
            while not (modes and modes[-1] == "MISSION"):
                assert time.monotonic() < deadline, f"Timed out; modes={modes}\n{log_path.read_text()}"
                step()
            ramp_start = time.monotonic()
            while jump_at is None or time.monotonic() - jump_at < 0.5:
                elapsed = time.monotonic() - ramp_start
                if elapsed < 0.3:
                    step(0.3 * elapsed)
                else:
                    first = jump_at is None
                    if first:
                        jump_at = time.monotonic()
                    step(0.09 + 0.12 + 0.3 * (elapsed - 0.3), mark=marked and first)
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        server.close()
        os.close(master)
        os.close(slave)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
    return after_jump


# Measured twice (2026-11-30): without the mark the pitch rate command climbs from 120 to about
# 260 (0.1 deg/s) and stays there to 0.3 s after the jump; with it, it drops to about 100 and
# recovers slowly. The median over 0.15-0.30 s after the jump is about 250 against about 130.
@pytest.mark.parametrize("marked, command_range", [(False, (235, 301)), (True, (60, 180))],
                         ids=["jump_not_marked", "jump_marked_reanchored"])
def test_reanchored_box_restarts_the_los_rate(tmp_path, monkeypatch, marked, command_range):
    trace = _pitch_command_after_a_box_jump(tmp_path, monkeypatch, marked)
    samples = [abs(command) for t, command in trace if 0.15 <= t <= 0.30]
    if os.environ.get("APM_BRIDGE_TEST_TRACE"):
        print(f"\nmarked={marked}: " + " ".join(f"{t:.2f}:{command}" for t, command in trace))
    assert len(samples) >= 5, samples
    command = sorted(samples)[len(samples) // 2]
    assert command_range[0] <= command <= command_range[1], (
        f"marked={marked}: median pitch rate command 0.15-0.30 s after the jump = {command} "
        f"(0.1 deg/s), expected {command_range}; samples {samples}")


def test_home_on_connect_before_aim(tmp_path, monkeypatch):
    """Startup homing: with gimbal.home_on_connect (default true) the node holds
    the selector off ("HOMING" on /fpv/gimbal_mode), the driver sends exactly one
    go_zero edge (pitch axis for C20S) and commands FPV + ANGLE 0 (encoder zero)
    until the encoder reaches the tolerance; only then AIM takes over (LOCK rate
    law)."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    context = Context()
    rclpy.init(context=context)
    node = Node("gimbal_home_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    modes = []
    node.create_subscription(String, "/fpv/gimbal_mode", lambda msg: modes.append(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    process = connection = None
    buffer = bytearray()
    controls = []
    reply_mtrs = []  # 与 controls 逐包对齐: 该包应答的俯仰编码器值 (0.01deg)
    start = time.monotonic()
    homing_motion = [4500, 3500, 2500, 1500, 800, 300, 0]  # 编码器逐步回零 (0.01deg)
    state = {"edge_seen": False, "motion_index": -1}
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
                "-p", f"gimbal_port:={os.ttyname(slave)}",
                "-p", "gimbal.model:=C20S", "-p", "gimbal.pitch_aim:=55.0",
                "-p", "gimbal.home_timeout_s:=4.0",
                "-p", "baro_compensation:=false",
                *CAMERA_ARGS,
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)

            def pump(duration):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    timestamp = round((time.monotonic() - start) * 1e6) & 0xffffffff
                    connection.sendall(encode(0x10, struct.pack("<I9h", timestamp, 0, 0, 0, 0, 0, 1000, 0, 0, 0)))
                    connection.sendall(encode(0x12, struct.pack("<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                                                                0, 0, 0, 0, 0, 0, 0)))
                    try:
                        connection.recv(4096)
                    except BlockingIOError:
                        pass
                    try:
                        buffer.extend(os.read(master, 4096))
                    except BlockingIOError:
                        pass
                    while len(buffer) >= 40:
                        if buffer[:2] != b"\xa9\x5b":
                            del buffer[0]
                            continue
                        packet = parse_ctrl(bytes(buffer[:40]), time.monotonic() - start)
                        del buffer[:40]
                        controls.append(packet)
                        if time.monotonic() - start < 1.0:
                            continue  # 假云台"上电"延迟: 先不回包, 让 DDS 发现追上初始 HOMING 瞬态样本
                        if packet.cmd == 4 and packet.go_zero & 2:
                            state["edge_seen"] = True
                        if state["edge_seen"] and state["motion_index"] + 1 < len(homing_motion):
                            state["motion_index"] += 1
                        reply_mtr = -homing_motion[max(state["motion_index"], 0)]
                        reply_mtrs.append(reply_mtr)
                        os.write(master, build_reply(cam0=0, mtr=(reply_mtr, 0, 0)))
                    executor.spin_once(timeout_sec=.005)
                    time.sleep(.005)

            def wait_for(predicate):
                deadline = time.monotonic() + 6
                while not predicate():
                    assert time.monotonic() < deadline, \
                        f"modes={modes}\ncontrols={[(c.cmd, c.go_zero, c.op_value) for c in controls[-8:]]}\n{log_path.read_text()}"
                    pump(.03)

            # 1) 启动即 HOMING (transient-local 首帧), 回中边沿已发出
            wait_for(lambda: modes and modes[0] == "HOMING")
            wait_for(lambda: any(c.cmd == 4 and c.go_zero & 2 for c in controls))
            # 2) 回中边沿前: 手动控制包全部为 FPV+角度 0 (编码器回零指令, fl_sens=15)
            first_edge = next(i for i, c in enumerate(controls) if c.cmd == 4 and c.go_zero & 2)
            for c in controls[:first_edge]:
                if c.cmd == 4:
                    assert c.wk_mode == [2, 2, 2] and c.op_type == [0, 0, 0] and c.op_value == [0, 0, 0], \
                        f"homing control was not FPV+ANGLE+0: {c.wk_mode} {c.op_type} {c.op_value}"
                    assert c.fl_sens == 15, f"FPV homing without fl_sens=15 crawls: {c.fl_sens}"
            # 3) go_zero 恰好一次 0->1 边沿 (之后位保持, 不重触)
            edges = sum(1 for i, c in enumerate(controls)
                        if c.go_zero & 2 and (i == 0 or not controls[i - 1].go_zero & 2))
            assert edges == 1, f"expected exactly one go_zero edge, saw {edges}"
            # 4) 应答编码器仍在容差外 (|deg| > 2) 的控制包必然处于回中期: 全零速
            for c, m in zip(controls, reply_mtrs):
                if c.cmd == 4 and abs(m) * 0.01 > 2.0:
                    assert c.op_value == [0, 0, 0], f"motion commanded while homing: {c.op_value}"
            # 5) 编码器进容差后回中完成, 模式进入 AIM 且 AIM 速率律开始驱动
            wait_for(lambda: "AIM" in modes)
            assert modes.index("HOMING") < modes.index("AIM")
            wait_for(lambda: any(c.cmd == 4 and c.op_value[1] > 0 for c in controls[-6:]))
            assert "Gimbal homed to mechanical zero" in log_path.read_text()
            assert "Gimbal homing timeout" not in log_path.read_text()
            # 6) go_zero 为一次性脉冲 (~100ms 后清位, 保持边沿语义整洁),
            #    之后不再出现任何新的置位
            wait_for(lambda: len(controls) > 3 and not any(c.go_zero & 2 for c in controls[-3:]))
            last_set = max(i for i, c in enumerate(controls) if c.go_zero & 2)
            assert last_set < len(controls) - 1, "go_zero bit never cleared after the pulse"
            assert not any(c.go_zero & 2 for c in controls[last_set + 1:]), \
                "go_zero bit re-asserted after the pulse"
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        server.close()
        os.close(master)
        os.close(slave)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_esc_telemetry_publishes_motor_rpm(tmp_path, monkeypatch):
    """0x16 PayloadEscTelemetry -> /fpv/motor_rpm: the FC already converts
    eRPM to mechanical rpm, the bridge passes values through; motors without
    the valid bit carry NaN."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(160 + os.getpid() % 60))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    context = Context()
    rclpy.init(context=context)
    node = Node("esc_telemetry_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    samples = []
    node.create_subscription(Float32MultiArray, "/fpv/motor_rpm",
                             lambda m: samples.append(list(m.data)), 10)
    process = connection = None
    log_path = tmp_path / "bridge.log"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)

            def pump(duration):
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    timestamp = round(time.monotonic() * 1e6) & 0xffffffff
                    # 4 motors: 0..2 live rpm (20000/30000/10000), motor 3 invalid bit clear
                    connection.sendall(encode(0x16, struct.pack(
                        "<IBB8H", timestamp, 4, 0x07, 20000, 30000, 10000, 0, 0, 0, 0, 0)))
                    try:
                        connection.recv(4096)
                    except BlockingIOError:
                        pass
                    executor.spin_once(timeout_sec=.005)
                    time.sleep(.005)

            pump(1.0)
            assert samples, f"no /fpv/motor_rpm samples\n{log_path.read_text()}"
            last = samples[-1]
            assert len(last) == 4
            assert last[0] == pytest.approx(20000.0, rel=1e-6)
            assert last[1] == pytest.approx(30000.0, rel=1e-6)
            assert last[2] == pytest.approx(10000.0, rel=1e-6)
            assert math.isnan(last[3])  # invalid bit clear -> NaN, not 0
    finally:
        shutdown(process)
        if connection is not None:
            connection.close()
        server.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


# ---------------------------------------------------------------------------------------------
# The MISSION gimbal command of the guidance node (drone_interceptor) on /fpv/gimbal_command
# (quadrotor_msgs/GimbalCommand): the executor runs it in place of its own LOS law while it is
# valid and fresh. gimbal.mission_command_from_interceptor (C++ default false, true in both
# parameter files) is the switch, gimbal.command_timeout (0.1 s) the freshness.
# ---------------------------------------------------------------------------------------------

GIMBAL_COMMAND_ARGS = ["-p", "gimbal.mission_command_from_interceptor:=true"]
# The tracking loop of both parameter files. With the C++ defaults (30 deg/s cap, 90 deg/s^2) a
# 1 rad/s command would reach the wire as -300 after 0.3 s; 600 / 900 / 0.12 s put the full
# -573 there within ~0.1 s, which is what the tests below assert.
MISSION_ARGS = GIMBAL_COMMAND_ARGS + ["-p", "gimbal.tracking_max_rate:=600.0",
                                      "-p", "gimbal.tracking_max_accel:=900.0",
                                      "-p", "gimbal.tracking_filter_tau:=0.12"]
VEHICLE_PARAMETERS = Path(__file__).resolve().parents[1] / "parameters/custom_link_parameters.yaml"
PITCH_DOWN = -573   # 1 rad/s camera pitch-down on the wire: vendor nose-up positive, 0.1 deg/s
EXECUTING = "MISSION gimbal: executing the guidance node's rate command"
OWN_LAW = "MISSION gimbal: no fresh rate command from the guidance node; own LOS law"
INVALID = "MISSION gimbal: the guidance node's rate command is invalid (valid = false); own LOS law"
REJECTING = "Rejecting gimbal rate command"


class _BridgeWithGimbal:
    """One bridge with a C20S gimbal on a pty and a fake FC over TCP, alone on its ROS domain.
    pump() streams the FC frames, publishes what the test set (the target box every iteration,
    the command stream at 50 Hz), reads every gimbal control packet, answers it like the gimbal
    (level attitude, the encoder of gimbal_pysim_test's default reply) and keeps `controls`.
    cli.timeout_s is shortened: the node's exit joins the motor_idle CLI query that the fake FC
    never answers, which otherwise adds the CLI timeout to every session.
    parameter_file: a --params-file for the node. It goes first, right after --ros-args: in rcl a
    file overrides every -p that precedes it on the command line (and only those), so the test's
    own -p arguments (the ports, the pty, the camera) and extra_args win over it."""

    def __init__(self, tmp_path, monkeypatch, extra_args=(), salt=0, parameter_file=None):
        monkeypatch.setenv("ROS_DOMAIN_ID", str(171 + (os.getpid() * 7 + salt) % 50))
        binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                      Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
        assert binary.is_file(), f"Build the bridge first: {binary}"
        self.log_path = tmp_path / f"bridge_gimbal_command_{salt}.log"
        self.server = socket.socket()
        self.server.bind(("127.0.0.1", 0))
        self.server.listen()
        self.server.settimeout(5)
        self.master, self.slave = pty.openpty()
        os.set_blocking(self.master, False)
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = Node(f"gimbal_command_test_{salt}", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.modes = []
        self.node.create_subscription(String, "/fpv/gimbal_mode", lambda msg: self.modes.append(msg.data),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mission_pub = self.node.create_publisher(Bool, "/fpv/mission_state", 1)
        self.bbox_pub = self.node.create_publisher(Detection2D, "/fpv/target_bbox", 10)
        self.command_pub = self.node.create_publisher(
            GimbalCommand, "/fpv/gimbal_command",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.armed = self.offboard = self.mission = False
        self.box = None        # (pitch, yaw) of the target LOS, published every pump iteration
        self.command = None    # ((x, y, z) rad/s, valid) published at 50 Hz while set
        self.controls = []
        self.buffer = bytearray()
        self.start = time.monotonic()
        self.last_command_at = 0.0
        self.process = self.connection = None
        self.log = self.log_path.open("w")
        self.process = subprocess.Popen([
            str(binary), "--ros-args",
            *(["--params-file", str(parameter_file)] if parameter_file else []),
            "-p", "link.transport:=tcp",
            "-p", f"link.tcp_port:={self.server.getsockname()[1]}",
            "-p", f"gimbal_port:={os.ttyname(self.slave)}",
            "-p", "gimbal.model:=C20S", "-p", "gimbal.home_on_connect:=false",
            "-p", "gimbal.pitch_hold:=12.0", "-p", "gimbal.pitch_aim:=55.0",
            "-p", "baro_compensation:=false", "-p", "cli.timeout_s:=0.3",
            *extra_args, *CAMERA_ARGS,
        ], stdout=self.log, stderr=subprocess.STDOUT)
        self.connection = self.server.accept()[0]
        self.connection.setblocking(False)

    def __enter__(self):
        return self

    def __exit__(self, *exception):
        shutdown(self.process)
        self.connection.close()
        self.server.close()
        os.close(self.master)
        os.close(self.slave)
        self.log.close()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        return False

    @property
    def log_text(self):
        return self.log_path.read_text()

    def pump(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert self.process.poll() is None, self.log_path.read_text()
            timestamp = round((time.monotonic() - self.start) * 1e6) & 0xffffffff
            # A full 24-byte fast frame with a level attitude (w = 16384): only then does the node
            # compose and publish the camera attitude on /fpv/gimbal, which every box is read with.
            self.connection.sendall(encode(0x10, struct.pack("<I10h", timestamp, 0, 0, 0, 0, 0, 1000, 16384, 0, 0, 0)))
            self.connection.sendall(encode(0x11, struct.pack("<IIih16HB", timestamp, 101325, 200, 2000, *([1500] * 16), 87)))
            self.connection.sendall(encode(0x12, struct.pack("<IHihBBiiiHHIH", timestamp, 24000, 0, 0, 0, 0,
                                                              0, 0, 0, 0, 0, (1 << 13) if self.offboard else 0, int(self.armed))))
            self.mission_pub.publish(Bool(data=self.mission))
            if self.box is not None:
                message = target_box(*self.box)
                message.header.stamp = self.node.get_clock().now().to_msg()
                message.header.frame_id = "camera_frame"
                self.bbox_pub.publish(message)
            if self.command is not None and time.monotonic() - self.last_command_at >= 0.02:
                self.publish_command(*self.command)
            try:
                self.connection.recv(4096)
            except BlockingIOError:
                pass
            try:
                self.buffer.extend(os.read(self.master, 4096))
            except BlockingIOError:
                pass
            while len(self.buffer) >= 40:
                if self.buffer[:2] != b"\xa9\x5b":
                    del self.buffer[0]
                    continue
                self.controls.append(parse_ctrl(bytes(self.buffer[:40]), time.monotonic() - self.start))
                del self.buffer[:40]
                os.write(self.master, build_reply(cam0=0))
            self.executor.spin_once(timeout_sec=.005)
            time.sleep(.005)

    def publish_command(self, rate, valid=True, stamp=None):
        """One GimbalCommand with the given rate (rad/s, camera FLU), stamped now by default."""
        self.last_command_at = time.monotonic()
        message = GimbalCommand()
        message.header.stamp = self.node.get_clock().now().to_msg() if stamp is None else stamp
        message.valid = valid
        message.rate = Vector3(x=float(rate[0]), y=float(rate[1]), z=float(rate[2]))
        self.command_pub.publish(message)

    def wait_for(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert self.process.poll() is None, self.log_path.read_text()
            assert time.monotonic() < deadline, \
                f"Timed out; modes={self.modes}\ncontrols={[(c.op_type, c.op_value) for c in self.controls[-6:]]}\n" \
                f"{self.log_path.read_text()}"
            self.pump(.03)

    def pitch(self):
        return self.controls[-1].op_value[1]

    def subscriptions(self, expect=None):
        """The bridge's subscriptions as {topic: [types]}, read once the node is up and its
        endpoints have reached this node's graph. /fpv/tracker_trigger is created right after the
        gimbal-command subscription, in the same constructor; the endpoints are discovered one by
        one and not in a fixed order (a read 0.3 s after the first one has missed the
        gimbal-command one under load), so with `expect` the poll ends when that topic shows, and
        without it only once two reads 0.4 s apart agree - that is what a "no subscription" case
        rests on."""
        deadline = time.monotonic() + 5
        stable_since = None
        previous = None
        while True:
            try:
                found = dict(self.node.get_subscriber_names_and_types_by_node("custom_link_bridge", "/"))
            except NodeNameNonExistentError:
                found = {}
            now = time.monotonic()
            if expect is not None and expect in found:
                return found
            if "/fpv/tracker_trigger" in found and found == previous:
                if stable_since is not None and now - stable_since >= .4:
                    return found
                stable_since = stable_since or now
            else:
                stable_since = None
            previous = found
            assert self.process.poll() is None, self.log_path.read_text()
            assert now < deadline, f"the bridge's subscriptions never settled in the graph: {found}"
            self.executor.spin_once(timeout_sec=.05)
            time.sleep(.05)

    def enter_mission(self):
        """Disarmed AIM -> armed -> MISSION (mission_state true + OFFBOARD in the FC's mode flags):
        the route test_actual_node_modes_and_bbox_subscription takes."""
        self.wait_for(lambda: self.modes and self.modes[-1] == "AIM"
                      and self.command_pub.get_subscription_count() > 0)
        self.armed = True
        self.pump(.1)
        self.mission = self.offboard = True
        self.wait_for(lambda: self.modes[-1] == "MISSION")


def test_gimbal_command_subscription_follows_mission_command_from_interceptor(tmp_path, monkeypatch):
    """gimbal.mission_command_from_interceptor decides whether the node subscribes
    /fpv/gimbal_command: with the C++ default (no parameter file, -p only) there is no such
    subscription; set, it is a quadrotor_msgs/msg/GimbalCommand subscription and the node says what
    it does with it; the vehicle's parameter file carries true, and -p false overrides the file."""
    with _BridgeWithGimbal(tmp_path, monkeypatch, salt=1) as bridge:
        subscriptions = bridge.subscriptions()
        assert "/fpv/gimbal_command" not in subscriptions, subscriptions
        assert "guidance node's rate command" not in bridge.log_text
    with _BridgeWithGimbal(tmp_path, monkeypatch, GIMBAL_COMMAND_ARGS, salt=2) as bridge:
        subscriptions = bridge.subscriptions(expect="/fpv/gimbal_command")
        assert subscriptions.get("/fpv/gimbal_command") == ["quadrotor_msgs/msg/GimbalCommand"], subscriptions
        assert "MISSION gimbal: the guidance node's rate command on /fpv/gimbal_command is executed while fresh" \
            in bridge.log_text
    # The vehicle's file (mission_command_from_interceptor: true) on its own, then overridden.
    assert yaml.safe_load(VEHICLE_PARAMETERS.read_text())["custom_link_bridge"]["ros__parameters"]["gimbal"][
        "mission_command_from_interceptor"] is True
    with _BridgeWithGimbal(tmp_path, monkeypatch, salt=3, parameter_file=VEHICLE_PARAMETERS) as bridge:
        subscriptions = bridge.subscriptions(expect="/fpv/gimbal_command")
        assert subscriptions.get("/fpv/gimbal_command") == ["quadrotor_msgs/msg/GimbalCommand"], subscriptions
    with _BridgeWithGimbal(tmp_path, monkeypatch, ["-p", "gimbal.mission_command_from_interceptor:=false"],
                           salt=4, parameter_file=VEHICLE_PARAMETERS) as bridge:
        subscriptions = bridge.subscriptions()
        assert "/fpv/gimbal_command" not in subscriptions, subscriptions
        assert "guidance node's rate command" not in bridge.log_text


def test_mission_executes_the_guidance_nodes_rate_command(tmp_path, monkeypatch):
    """In MISSION a fresh command owns the pitch axis: rate.y = +1 rad/s (camera pitch-down) is on
    the wire as -573 within ~0.1 s of the stream starting and stays while the 50 Hz stream runs;
    (0, 0, 0) brings it to 0 the same way. No box is sent - the own law would command zero - so the
    command is what moves the axis. Roll and yaw (absent on the C20S) stay 0, the packets stay
    LOCK + real speed, and the one switch to the command is logged once."""
    with _BridgeWithGimbal(tmp_path, monkeypatch, MISSION_ARGS, salt=5) as bridge:
        bridge.enter_mission()
        bridge.pump(.2)
        assert all(c.op_value == [0, 0, 0] for c in bridge.controls[-10:]), \
            [c.op_value for c in bridge.controls[-10:]]
        began = time.monotonic()
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN, timeout=1)
        assert time.monotonic() - began < .3, "the command took too long to reach the wire"
        # Stays while the stream runs: every packet of the next 0.3 s. (A packet of another value
        # would be the command gone stale for a tick - i.e. the stream interrupted for 0.1 s.)
        mark = len(bridge.controls)
        bridge.pump(.3)
        off = [c.op_value[1] for c in bridge.controls[mark:] if c.op_value[1] != PITCH_DOWN]
        assert not off, f"the command did not hold the axis: {off} of {len(bridge.controls) - mark}"
        last = bridge.controls[-1]
        assert last.wk_mode == [1, 1, 1] and last.op_type == [2, 2, 2], (last.wk_mode, last.op_type)
        assert last.op_value[0] == last.op_value[2] == 0, last.op_value
        bridge.command = ((0.0, 0.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == 0, timeout=1)
        bridge.pump(.2)
        assert all(c.op_value[1] == 0 for c in bridge.controls[-10:]), \
            [c.op_value for c in bridge.controls[-10:]]
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN, timeout=1)
        bridge.pump(.2)
        assert all(c.op_value[1] == PITCH_DOWN for c in bridge.controls[-10:])
        assert bridge.log_text.count(EXECUTING) == 1, bridge.log_text
        assert OWN_LAW not in bridge.log_text


def test_mission_gimbal_falls_back_to_its_own_law_when_the_command_stops(tmp_path, monkeypatch):
    """The stream stops: command_timeout (0.1 s) later the own LOS law is back - one log line
    within 0.3 s says so - and with no box the pitch rate decays from -573 to 0 through the own
    law's filter. A restarted stream is executed again (a second "executing" line): one transition
    each way, no more."""
    with _BridgeWithGimbal(tmp_path, monkeypatch, MISSION_ARGS, salt=6) as bridge:
        bridge.enter_mission()
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN)
        bridge.pump(.2)
        stopped = time.monotonic()
        bridge.command = None
        bridge.wait_for(lambda: OWN_LAW in bridge.log_text, timeout=1)
        assert time.monotonic() - stopped < .3, "the own law came back more than 0.3 s after the stream stopped"
        bridge.wait_for(lambda: bridge.pitch() == 0, timeout=2)
        bridge.pump(.2)
        assert all(c.op_value[1] == 0 for c in bridge.controls[-10:]), \
            [c.op_value for c in bridge.controls[-10:]]
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN, timeout=1)
        bridge.pump(.2)
        assert all(c.op_value[1] == PITCH_DOWN for c in bridge.controls[-10:])
        assert bridge.log_text.count(EXECUTING) == 2, bridge.log_text
        assert bridge.log_text.count(OWN_LAW) == 1, bridge.log_text


def test_rejected_gimbal_commands_leave_the_node_running(tmp_path, monkeypatch):
    """A command the executor cannot take is refused with one log line and nothing else changes:
    rate.y = NaN, a stamp 1 s ahead of the node's clock and a stamp of negative seconds - the
    node stays up, in MISSION and answering the gimbal - and none is executed (with the stream
    stopped the pitch decays to 0 and stays). A good command after them is executed. Without the
    catch the first two leave the executor and the node dies; the negative one is refused before
    rclcpp::Time can throw its std::runtime_error (which the catch of invalid_argument alone did
    not take, found by the final review of 2026-12-29)."""
    with _BridgeWithGimbal(tmp_path, monkeypatch, MISSION_ARGS, salt=7) as bridge:
        bridge.enter_mission()
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN)
        bridge.command = None
        bridge.pump(.05)
        bridge.publish_command((0.0, math.nan, 0.0))
        bridge.wait_for(lambda: f"{REJECTING}: Non-finite gimbal rate command" in bridge.log_text, timeout=1)
        rejected_at = time.monotonic()
        answered = len(bridge.controls)
        bridge.pump(.3)
        assert bridge.process.poll() is None, bridge.log_text
        assert bridge.modes[-1] == "MISSION", bridge.modes
        assert len(bridge.controls) > answered + 5, "the node stopped answering the gimbal"
        bridge.wait_for(lambda: bridge.pitch() == 0, timeout=2)
        # The rejection line is throttled to one per 2 s: let the window pass, so the second
        # rejection is on record too (the decay above used most of it).
        while time.monotonic() - rejected_at < 2.2:
            bridge.pump(.05)
        ahead = Time(nanoseconds=bridge.node.get_clock().now().nanoseconds + 1_000_000_000).to_msg()
        bridge.publish_command((0.0, 1.0, 0.0), stamp=ahead)
        bridge.wait_for(lambda: f"{REJECTING}: Invalid gimbal rate command age" in bridge.log_text, timeout=1)
        answered = len(bridge.controls)
        bridge.pump(.3)
        assert bridge.process.poll() is None, bridge.log_text
        assert bridge.modes[-1] == "MISSION", bridge.modes
        assert len(bridge.controls) > answered + 5, "the node stopped answering the gimbal"
        assert all(c.op_value[1] == 0 for c in bridge.controls[-10:]), \
            "a command stamped ahead of the clock was executed"
        rejected_at = time.monotonic()
        bridge.command = None
        while time.monotonic() - rejected_at < 2.2:
            bridge.pump(.05)
        bridge.publish_command((0.0, 1.0, 0.0), stamp=TimeMsg(sec=-1, nanosec=500_000_000))
        bridge.wait_for(lambda: f"{REJECTING}: Negative timestamp" in bridge.log_text, timeout=1)
        answered = len(bridge.controls)
        bridge.pump(.3)
        assert bridge.process.poll() is None, bridge.log_text
        assert bridge.modes[-1] == "MISSION", bridge.modes
        assert len(bridge.controls) > answered + 5, "the node stopped answering the gimbal"
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN, timeout=1)
        assert bridge.log_text.count(REJECTING) == 3, bridge.log_text


def test_invalid_gimbal_command_leaves_the_axis_to_the_boxes(tmp_path, monkeypatch):
    """valid = false: the executor ignores the command and runs its own law on the boxes that keep
    arriving - the box (.4, .2) drives the pitch as it does without any command - and valid = true
    hands the axis back to the command while the same boxes keep coming.

    The own law on that box: gain 2.0 x 0.4 rad / cos(0.2) = 0.82 rad/s = 46.8 deg/s, so -468
    once settled and about -460 after 0.5 s of the 0.12 s filter - nowhere near the -573 of the
    command or the 0 of no law at all."""
    own_law_band = (-470, -420)
    with _BridgeWithGimbal(tmp_path, monkeypatch, MISSION_ARGS, salt=8) as bridge:
        bridge.enter_mission()
        bridge.box = (.4, .2)
        bridge.pump(.5)
        own_law = [c.op_value[1] for c in bridge.controls[-10:]]
        assert all(own_law_band[0] <= value <= own_law_band[1] for value in own_law), own_law
        bridge.command = ((0.0, 1.0, 0.0), False)
        bridge.pump(.5)
        own_law = [c.op_value[1] for c in bridge.controls[-10:]]
        assert all(own_law_band[0] <= value <= own_law_band[1] for value in own_law), \
            f"a valid=false command was executed: {own_law}"
        assert REJECTING not in bridge.log_text
        bridge.command = ((0.0, 1.0, 0.0), True)
        bridge.wait_for(lambda: bridge.pitch() == PITCH_DOWN, timeout=1)
        bridge.pump(.3)
        assert all(c.op_value[1] == PITCH_DOWN for c in bridge.controls[-10:]), \
            [c.op_value for c in bridge.controls[-10:]]
        # Back to valid = false while the stream is alive: the executor says so - the invalid
        # command, not a stream that stopped - and the box drives the axis again.
        bridge.command = ((0.0, 1.0, 0.0), False)
        bridge.wait_for(lambda: INVALID in bridge.log_text, timeout=1)
        bridge.wait_for(lambda: own_law_band[0] <= bridge.pitch() <= own_law_band[1], timeout=2)
        bridge.pump(.5)
        own_law = [c.op_value[1] for c in bridge.controls[-10:]]
        assert all(own_law_band[0] <= value <= own_law_band[1] for value in own_law), own_law
        assert bridge.log_text.count(EXECUTING) == 1 and OWN_LAW not in bridge.log_text, bridge.log_text


def test_negative_stamp_on_the_target_box_leaves_the_node_running(tmp_path, monkeypatch):
    """The same refusal on the stream the bridge has always taken: a target box stamped with
    negative seconds is dropped with one line, and the node stays up, in MISSION and on the next
    good box. rclcpp::Time throws std::runtime_error on such a stamp; before the guard that throw
    left the callback and ended the node with the FC link."""
    own_law_band = (-470, -420)
    with _BridgeWithGimbal(tmp_path, monkeypatch, MISSION_ARGS, salt=9) as bridge:
        bridge.enter_mission()
        bridge.box = (.4, .2)
        bridge.wait_for(lambda: own_law_band[0] <= bridge.pitch() <= own_law_band[1], timeout=2)
        negative = TimeMsg(sec=-1, nanosec=0)
        bad_box = target_box(.4, .2)
        bad_box.header.stamp = negative
        bad_box.header.frame_id = "camera_frame"
        bridge.bbox_pub.publish(bad_box)
        bridge.wait_for(lambda: "Ignoring a target box with a negative timestamp" in bridge.log_text, timeout=2)
        bridge.pump(.5)
        assert bridge.process.poll() is None, bridge.log_text
        assert bridge.modes[-1] == "MISSION", bridge.modes
        assert all(own_law_band[0] <= c.op_value[1] <= own_law_band[1] for c in bridge.controls[-10:]), \
            [c.op_value for c in bridge.controls[-10:]]
