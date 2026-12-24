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
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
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
