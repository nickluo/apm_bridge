#!/usr/bin/env python3
"""MISSION 模式真机云台验证: 真云台 + 真节点 + 假飞控(TCP) + 闭环 LOS 仿真 (节点直连云台串口)。

立装 C20S (2026-12-14): 关节零位光轴朝天, AIM 停在机头上方 80°; MISSION 窗口是相机相对机身的
FLU 俯仰 [-90+pitch_mission_min, -90+pitch_mission_max] (默认 -20/45 = 机头上方 45° 到过顶 20°),
桥把它经安装换算到关节域 [-45°, 20°] 后门控。窗口边界没换算时 (2026-12-14 之前), AIM 关节 -10°
落在未平移的窗口 [20°, 110°] 之外, 目标在光轴下方的修正全被置零 —— 本脚本的 P3 起会全部失败。

场景 (水平机身):
  P0  AIM 基线                      相机上视角 ≈ 80°
  P1a 仅武装 → P1b mission=true     进入 MISSION (armed 必须先于 mission, 否则 mission_blocked 锁存)
  P2  目标在 AIM 线上方             跟得上
  P3+ 目标逐级下移 (每级 ≤ 15°, 始终在视场内)   每一级都要收敛 —— 下方修正不被窗口拦截
  P4  LOS 停发                      减速保持
  P5  退 MISSION                    未 airborne: 回 AIM 上视
  P6  解除武装                      仍 AIM

闭环目标: 订阅 /fpv/gimbal 的相机俯仰, 视线角 pitch(down+) = cam_up - target_up (yaw = 0), 按节点的
相机内参 (parameters/custom_link_parameters.yaml 顶层 camera 段) 投成框; 框出图像时不发 (等价于
跟踪器丢目标)。

用法:
  ROS_DOMAIN_ID=<id> python3 mission_live.py [--port /dev/ttyUSB0] [--targets 88 75 60 45 60]
                                             [--binary <custom_link_bridge_node>] [--set gimbal.x:=y ...]
注意: 假飞控的 0x10 必须是完整 24 字节帧 (节点丢弃短帧, 那样 /fpv/gimbal 不会有数据)。
"""
import argparse
import math
import os
import socket
import struct
import subprocess
import sys
import time

import yaml
from vision_msgs.msg import Detection2D
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from sitl_odometry_test import encode

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
BINARY = os.path.join(WS, "build/apm_bridge/custom_link_bridge_node")
PARAMS = os.path.join(HERE, "..", "..", "parameters", "custom_link_parameters.yaml")
DEG = math.pi / 180
DWELL = 8.0       # s per MISSION target phase
TOLERANCE = 3.0   # deg: converged when the last 2 s average is this close to the target


class Harness(Node):
    def __init__(self):
        super().__init__('mission_live_harness')
        self.mode = None
        self.cam_up = None    # deg: camera boresight elevation above the horizon (FLU pitch negated)
        self.modes_hist = []
        self.samples = []     # (t, mode, cam_up)
        self.create_subscription(String, "/fpv/gimbal_mode", self.cb_mode,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Imu, "/fpv/gimbal", self.cb_cam, qos_profile_sensor_data)
        self.mission_pub = self.create_publisher(Bool, "/fpv/mission_state", 1)
        self.bbox_pub = self.create_publisher(Detection2D, "/fpv/target_bbox", 10)
        self.t0 = time.monotonic()

    def cb_mode(self, m):
        self.mode = m.data
        if not self.modes_hist or self.modes_hist[-1] != m.data:
            self.modes_hist.append(m.data)

    def cb_cam(self, m):
        q = m.orientation
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))  # FLU, down +
        self.cam_up = -pitch
        self.samples.append((time.monotonic() - self.t0, self.mode, self.cam_up))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument("--port", default="/dev/ttyUSB0", help="gimbal serial port")
    ap.add_argument("--binary", default=BINARY, help="custom_link_bridge_node to run")
    ap.add_argument("--targets", type=float, nargs="+", default=[88.0, 75.0, 60.0, 48.0, 60.0],
                    help="world target elevations (deg) for the MISSION phases, in order; keep each "
                         "step within the vertical field of view (about 24 deg)")
    ap.add_argument("--set", action="append", default=[], metavar="NAME:=VALUE",
                    help="bridge node parameter override, e.g. --set gimbal.pitch_mission_max:=0.0 "
                         "(min must stay below max, or the node refuses to start)")
    args = ap.parse_args()

    camera = yaml.safe_load(open(PARAMS))["custom_link_bridge"]["ros__parameters"]["camera"]
    if camera.get("intrinsics"):
        fx, fy, cx, cy = (camera["intrinsics"][i] for i in (0, 4, 2, 5))
    else:
        fx = fy = (camera["width_px"] / 2.0) / math.tan(math.radians(camera["fov_deg"]) / 2.0)
        cx, cy = camera["width_px"] / 2.0, camera["height_px"] / 2.0

    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(10)
    tcp_port = server.getsockname()[1]
    rclpy.init()
    h = Harness()
    log_path = "/tmp/mission_live_node.log"
    state = dict(armed=False, mission=False, target=None, publish=True)

    def pump(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError(f"bridge node exited with {proc.returncode}; see {log_path}")
            ts = round(time.monotonic() * 1e6) & 0xffffffff
            try:
                # Full 24-byte fast frame with a level attitude (w = 16384): only then does the node
                # compose and publish the camera attitude on /fpv/gimbal.
                conn.sendall(encode(0x10, struct.pack("<I10h", ts, 0, 0, 0, 0, 0, 1000, 16384, 0, 0, 0)))
                conn.sendall(encode(0x11, struct.pack("<IIih16HB", ts, 101325, 200, 2000, *([1500] * 16), 87)))
                mode_flags = (1 << 13) if state["armed"] else 0   # OFFBOARD bit: rc_manual = false
                conn.sendall(encode(0x12, struct.pack("<IHihBBiiiHHIH", ts, 24000, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                                      mode_flags, int(state["armed"]))))
                conn.recv(65536)
            except (BlockingIOError, socket.error):
                pass
            h.mission_pub.publish(Bool(data=state["mission"]))
            box = Detection2D()
            box.header.stamp = h.get_clock().now().to_msg()
            if state["target"] is not None and state["publish"] and h.cam_up is not None:
                offset = h.cam_up - state["target"]   # > 0: target below the boresight
                u = cx
                v = cy + fy * math.tan(offset * DEG)
                if abs(u - cx) <= camera["width_px"] / 2 and abs(v - cy) <= camera["height_px"] / 2:
                    box.header.frame_id = "camera_frame"
                    box.bbox.center.position.x = u
                    box.bbox.center.position.y = v
                    box.bbox.size_x = box.bbox.size_y = 200.0
            h.bbox_pub.publish(box)   # no frame_id = no box: the tracker lost the target
            rclpy.spin_once(h, timeout_sec=0.002)
            time.sleep(0.01)

    def phase(name, dur, **kw):
        state.update(kw)
        start = time.monotonic() - h.t0
        print(f"--- {name} ({dur}s)", flush=True)
        pump(dur)
        seg = [c for t, _, c in h.samples if start + dur - 2.0 <= t <= start + dur]
        if not seg:
            print("    (no /fpv/gimbal samples)")
            return None
        mean = sum(seg) / len(seg)
        print(f"    last 2 s: mode={h.mode} camera-up mean {mean:+.2f} deg ({min(seg):+.2f}..{max(seg):+.2f})",
              flush=True)
        return mean

    failures = []

    def check(cond, msg):
        print(f"  {'PASS' if cond else 'FAIL'}: {msg}", flush=True)
        if not cond:
            failures.append(msg)

    proc = subprocess.Popen([args.binary, "--ros-args", "--params-file", os.path.abspath(PARAMS),
                             "-p", "link.transport:=tcp", "-p", f"link.tcp_port:={tcp_port}",
                             "-p", f"gimbal_port:={args.port}", "-p", "baro_compensation:=false",
                             *sum((["-p", item] for item in args.set), [])],
                            stdout=open(log_path, "w"), stderr=subprocess.STDOUT)
    conn = None
    try:
        try:
            conn = server.accept()[0]
        except socket.timeout:
            # 节点在构造里就退出了 (例如 --set 给了被拒绝的参数): 报出退出码和日志位置, 而不是
            # 抛一段没有上下文的 socket.timeout
            raise RuntimeError(f"the bridge node did not connect to the fake FC within "
                               f"{server.gettimeout():.0f} s (exit code {proc.poll()}); see {log_path}") from None
        conn.setblocking(False)
        print(f"node pid {proc.pid}, fake FC tcp {tcp_port}, gimbal {args.port}, node log {log_path}", flush=True)
        pump(2.0)
        a = phase("P0 AIM baseline", 6.0, armed=False, mission=False, target=None)
        check(h.mode == "AIM", f"mode = AIM (got {h.mode})")
        check(a is not None and 70 < a < 90, f"AIM looks about 80 deg up (mean {a})")
        phase("P1a armed only", 2.0, armed=True, mission=False, target=None)
        check(h.mode == "AIM", f"still AIM once armed (got {h.mode})")
        phase("P1b mission = true", 2.0, armed=True, mission=True, target=None)
        check(h.mode == "MISSION", f"MISSION entered (got {h.mode}, history {h.modes_hist})")
        last = a
        for i, target in enumerate(args.targets):
            m = phase(f"P{2 + i} MISSION target {target:+.0f} deg", DWELL, armed=True, mission=True, target=target)
            check(m is not None and abs(m - target) < TOLERANCE,
                  f"converged to {target:+.0f} deg ({'no data' if m is None else f'mean {m:+.2f}'})")
            last = target
        m = phase("P-last LOS withdrawn (hold)", 4.0, armed=True, mission=True, target=last, publish=False)
        check(m is not None and abs(m - last) < TOLERANCE, f"holds about {last:+.0f} deg without LOS ({m})")
        m = phase("P-end leave MISSION", 6.0, armed=True, mission=False, target=None, publish=False)
        check(h.mode == "AIM", f"back to AIM on the ground (got {h.mode})")
        check(m is not None and m > 70, f"AIM line again (mean {m})")
        m = phase("P-disarm", 4.0, armed=False, mission=False, target=None, publish=False)
        check(h.mode == "AIM" and m is not None and m > 70, f"still AIM after disarm (mode {h.mode}, mean {m})")
    finally:
        proc.terminate()
        try:
            proc.wait(5)
        except Exception:
            proc.kill()
        if conn is not None:
            conn.close()
        server.close()
        rclpy.shutdown()

    print(f"\n{'ALL PASS' if not failures else 'FAILED: ' + '; '.join(failures)}", flush=True)
    print(f"mode history: {' -> '.join(h.modes_hist)}")
    sys.exit(0 if not failures else 1)


if __name__ == "__main__":
    main()
