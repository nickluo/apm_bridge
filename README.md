# apm_bridge

Hardware and AirSim SITL use **the same `CustomLinkVehicleNode` executable** and
the same **custom Betaflight protocol**. No MSP is used by the SITL implementation.
The existing hardware launch/link interfaces are preserved; actuated gimbals now
share the AIM/MISSION/HORIZON state machine described below.

## Build and launch

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select apm_bridge --cmake-args \
  -DAPM_BRIDGE_AIRSIM=ON -DAIRSIM_ROOT=/path/to/cosys_airsim
source install/setup.bash
ros2 launch apm_bridge sitl.launch.py
```

The CMake option builds **only the camera RPC dependency** from the Cosys-AirSim
rpclib sources with the ROS compiler. It does not link Unreal's incompatible
prebuilt libc++ libraries. Without this option, hardware and custom-link SITL
still build; disable the optional camera with `gimbal_enabled:=false`.

The SITL parameters set mass to **2.0 kg**, turn off voltage/pressure
compensation, and disable the real gimbal serial port. Build/start Betaflight
SITL with `USE_CUSTOM_LINK`, then start the bridge before starting AirSim.
Use the calibrated 2 kg `BetaFlight` vehicle model and EEPROM described in
Cosys-AirSim's `docs/betaflight_sitl.md`.

### Custom-link connection topology

```text
AirSim BetaFlight adapter -- custom link --> node relay :5764
                                             |
ROS control / arm ---- CustomLinkVehicleNode -+-- custom link --> BF :5763
ROS IMU / RC / state <------------------------+<-- telemetry ----+
AirSim rotors <--------- mixer frame 0x13 ----+
AirSim camera API :41451 <--- camera pose control / orientation ---> /fpv/gimbal
```

In AirSim's `settings.json`, set the BetaFlight vehicle's **`TcpPort` to 5764**,
not 5763. Restart the Play session after changing settings:

```json
{
  "SettingsVersion": 2.0,
  "SimMode": "Multirotor",
  "Vehicles": {
    "Copter": {
      "VehicleType": "BetaFlight",
      "UdpIp": "127.0.0.1",
      "TcpPort": 5764,
      "RC": {"RemoteControlID": -1, "AllowAPIWhenDisconnected": true}
    }
  }
}
```

Do not enable AirSim API flight control, run another control publisher, or
run an external UDP FDM injector. The relay forwards AirSim's simulation
input frames **0x21/0x22/0x23**, forwards FC telemetry and **0x13** motor output
back to AirSim, and reserves **0x20** exclusively for the existing ROS
custom-link client. Frames are CRC-validated and assembled before forwarding,
so fragmented TCP input cannot interleave with ROS control frames.

Launch arguments: `tcp_host`, `tcp_port` select the FC; `airsim_link_port`
selects the relay listener; `airsim_host`, `airsim_port`, `vehicle_name`,
`camera_name` select the optional camera API. `gimbal_enabled` and `parameters`
select the camera/configuration.

## Gimbal abstraction

`apm_bridge::Gimbal` defines the shared `start()`, `stop()` and
`updateVehicleState(imu, gravity)`, `setMode(mode)` and `updateTargetLos(target)`
interface, with an orientation callback.
`xfrobot::GimbalControl` implements the serial backend and
`custom_link_bridge::AirsimGimbal` implements the camera RPC backend.
`apm_bridge::StrapdownGimbal` implements a camera with a fixed body-relative pitch.
`createGimbal` selects/configures the backend from the existing parameters.
`CustomLinkVehicleNode` holds only `std::unique_ptr<Gimbal>` and publishes the
callback message; it does not depend on concrete drivers, protocol status,
fusion flags, polling timers or heading-composition details.

The input is vehicle FLU-to-ENU orientation and body specific acceleration.
All callbacks preserve camera FLU-to-ENU orientation, camera FLU rates and the
legacy heading-relative Euler slots. Serial communication stays above 50 Hz;
AirSim polls with a 20 ms minimum delay plus RPC latency. Serial status logging and optional
FRD/NEU UAV-data conversion live in the serial backend. Lifecycle stop is
idempotent and cancels callbacks/joins workers before the node is destroyed.
The hardware `run()`, `getOrientationFLU()` and command APIs remain available
for existing standalone callers and protocol tests.

Only an explicitly disabled AirSim gimbal returns no object. Invalid backend configuration or missing
AirSim SDK is an explicit error; serial-open failures are logged without
publishing success-shaped gimbal data.

### Shared C20S / C40D / C200T pose reconstruction

Serial and AirSim use `gimbalCameraToWorld` for all three models. With FRD
encoder angles `(roll, pitch, yaw)`, the camera FLU-to-ENU orientation is
`q_body * q_z(-yaw) * q_x(roll) * q_y(-pitch)`: complete vehicle attitude,
followed by the yaw-roll-pitch joint chain. Pitch here is the nose-up-positive
FRD joint domain; the raw vendor pitch encoder `mtr_angle[0]` is nose-down
positive (bench, 2026-10-26), so the serial backend negates it into the chain.
The roll/yaw encoder signs (right-roll / clockwise positive) are model
predictions, unverified on the single-axis C20S. Only the available axes differ:

| Model | Roll | Pitch | Yaw |
| --- | --- | --- | --- |
| C20S | absent | present | absent |
| C40D | present | present | absent |
| C200T | present | present | present |

Absent encoder slots are ignored, not interpreted as zero world rotation;
those degrees of freedom remain coupled to the vehicle. The base installation
is `gimbal.mount_rotation` (row-major 3x3, default identity; no mounting flip is
inferred from `inv_flag`): the composition is
`q_body * q_mount * q_z(-yaw) * q_x(roll) * q_y(-pitch)`, and the three columns
of the matrix are the camera X (optical axis), Y (image left) and Z (image up)
directions in the body ROS FLU frame (`base_link`) at encoder zero. Identity
means the camera looks along the body nose with image up along body up. The
vehicle's C20S is mounted upright - at encoder zero the camera looks along body
+Z, a nose-up-positive joint turns over the zenith toward the tail, the nose
side is negative joint - which is `[0,0,-1; 0,1,0; 1,0,0]`. Write the elements as
float literals (YAML integers become an `integer_array` and clash with the
double declaration); the matrix must be orthonormal with det +1, and with a
pitch axis its second column (the joint axis, the camera's image-left direction)
must point along the body +Y axis within 10 degrees - a camera rolled 180 deg
about its own optical axis is rejected, because a nose-up-positive joint would
then turn the boresight toward the nose instead of the tail. A configured MISSION
window whose joint-domain bounds do not overlap the mechanical travel is
rejected as well.

The mount converts between joint-domain quantities and the camera attitude: the
pose above, the AirSim backend's virtual encoders and joint targets, the
mechanical-travel clamp of the AIM setpoint and the joint-domain bounds of the
MISSION window. It does not change what `pitch_aim` and the MISSION window mean
(the camera's pitch relative to the body) nor the vendor servo domains: with the
pitch axis along body Y, the boresight's elevation above the nose is
`pitch joint + mountBoresightElevationDeg()` - 0 deg for identity, +90 deg for
the upright mount - so the same window numbers select a joint range shifted by
-90 deg on the vehicle (2026-12-14 bench: with the bounds left unshifted, every
correction toward the image bottom was zeroed in MISSION on the real gimbal).

The serial backend reorders `mtr_angle` from **pitch/roll/yaw** into the joint
chain; it never mixes absolute `cam_angle` roll/pitch with vehicle heading.
`cam_angle` remains available to the existing stabilization/protection control
policies. Vehicle attitude is snapshotted with each valid encoder packet, so
repeated publications of one timestamp have one pose. The FC attitude and the
encoder feedback are independent streams, so the FC attitude is time-aligned to
the encoder packet's epoch before composing: a skew of at most 5 ms is composed
directly, 5-100 ms is re-epoched by propagating the FC attitude with the
same-message FC gyro (residual error = gyro bias x skew), and a larger skew - or
unavailable FC rates - suppresses the pose for that packet (2026-11-09: at the
old 200-ms gate a 180 deg/s body rate rotated the composed pose by omega*skew,
which under bank became the j*sin(roll) false azimuth that destabilized the
2026-11-08 intercept guidance). Publication also stops for **all models** when
the vehicle attitude or the encoder feedback is missing, invalid or older than
200 ms, even when `send_uav_data=false`; that switch only disables the vendor's
optional onboard fusion input. Angular rates are the gimbal's camera-frame gyro
`cam_rate` (axis order pitch/roll/yaw) reordered into FLU as
`[+cam_rate[1], +cam_rate[0], -cam_rate[2]]` (bench-verified sign model) before
EMA filtering; absent motors do not imply zero camera gyro rates.

AirSim derives virtual encoders from the body-relative camera rotation with
axis-aware yaw-roll-pitch decomposition - for the control chain only (joint
targets, trajectory seeding, roll-protection input). The published orientation,
the legacy Euler slots and the finite-differenced angular rates come from the
simulator's MEASURED camera attitude (`simGetCameraInfo`): the best available
truth of where the camera actually points. Since 2026-11-09 (c96e375) the
measured pose is not projected onto the actuable-joint manifold before
publication - off-manifold roll/yaw components would be absorbed into the
extracted pitch (~2x angular exaggeration of camera error at |roll| > 60 deg,
2026-11-08 intercept runs). Pitch crossing +/-90 degrees is preserved. At a
three-axis roll singularity, equivalent pitch and yaw values preserve the
rotation, not unique physical encoder readings. Legacy Euler slots are
heading-relative in both backends - the serial backend derives them from the
reconstructed pose, the AirSim backend from the measured one - and
`getOrientationFLU()` (serial backend) returns that relative orientation,
whereas the callback publishes the complete ENU orientation.

`gimbal_interface_test` checks all three models using serial PTYs and AirSim RPC
simulation against independent rotation-matrix ground truth: mixed vehicle and
joint attitudes, ignored absent-axis slots, roll singularities, pitch beyond
+/-90 degrees, gyro signs, freshness and stable timestamps. Existing
AIM/MISSION/HORIZON targets and model-specific protection policies are retained;
AirSim HORIZON now applies the same yaw-roll-pitch joint constraints as MISSION,
rather than projecting through a separate ZYX rotation order.
With `APM_BRIDGE_AIRSIM=ON`, opt in to `APM_BRIDGE_AIRSIM_LIVE_TEST=ON` to register
`gimbal_airsim_live_test`. It reads 20 poses from an already running AirSim
instance (default `127.0.0.1:41451`, first vehicle, camera `0`, C20S), injects
virtual encoders and vehicle attitude into a PTY serial backend, and requires
less than 0.1-degree reconstruction error against the simulator's camera pose.
It never sends AirSim camera, vehicle or flight-control commands. Optional
`APM_BRIDGE_AIRSIM_HOST`, `APM_BRIDGE_AIRSIM_VEHICLE`, `APM_BRIDGE_AIRSIM_CAMERA`
and `APM_BRIDGE_AIRSIM_MODEL` environment variables select the endpoint/model.
The live test requires a matching aligned camera and sufficiently slow motion
because the two RPC pose reads are not simultaneous; it is not a dynamic flight
test.

### AIM / MISSION / HORIZON

`CustomLinkVehicleNode` is the only process that talks to the gimbal and the only
`/fpv/gimbal` publisher. Do not run the former Tracker camera-control worker alongside
it. Since 2026-12-29 the MISSION rates can come from drone_interceptor: that node
publishes `quadrotor_msgs/msg/GimbalCommand` on `/fpv/gimbal_command` and this node
executes it (see "MISSION command from drone_interceptor" below). The current mode is
published on `/fpv/gimbal_mode` (`std_msgs/msg/String`, transient-local).

| Mode | Selection | Actuated camera behavior |
| --- | --- | --- |
| HOMING | First connection of the serial gimbal when `gimbal.home_on_connect` is true (default) | FPV + angle 0 (encoder zero = mechanical zero, bench-verified `mtr = -op`) with `fl_sens=15`; all axes are driven to encoder zero before any mode control runs. Ends when every present axis is within `gimbal.home_tolerance_deg` of zero or after `gimbal.home_timeout_s` (warning, mode control resumes). Once per node lifetime. |
| AIM | Disarmed/startup, manual aiming before a mission, or a new tracker `ON` | Serial C20S: vendor command 4, LOCK + real rate (position P plus body-pitch-rate feed-forward, gimbal-IMU pitch domain; FPV mode is no longer used); AirSim: explicit joint angles. Camera +X aims toward body ROS FLU +Z (up), offset by `pitch_aim` (body-relative pitch `-90 + pitch_aim`, up = -90 deg), within joint limits. |
| MISSION | `/fpv/mission_state=true` and FC OFFBOARD authorized | Center LOS pitch/yaw at zero using external feedback + compensated rate feedforward; command 4, LOCK + REAL_SPEED, with mechanical limits. While a valid `/fpv/gimbal_command` is fresh and `gimbal.mission_command_from_interceptor` is true, its rates are executed instead of the node's own LOS law (same limits, window gate and protection). |
| HORIZON | Mission exit, tracker `OFF`, API manual request, or pilot takeover while airborne | Keep heading aligned with the body and pitch at `pitch_hold` above horizontal. Stabilize roll on models that have a roll motor. |

Startup order for the serial gimbal is **connect → HOMING (mechanical zero) → AIM**
(the node's initial `/fpv/gimbal_mode` sample is already `HOMING`, published before
the gimbal worker starts). Real-hardware note (C20S fw38, 2026-10-30): the vendor
`go_zero` recenter bit is a no-op on this model — neither recenters nor interferes
with commands — so homing actively drives FPV angle 0 instead; the `go_zero` edge
is still emitted as a ~100 ms pulse for other models. The strapdown/AirSim backends
have no homing semantics (`homed()` is always true) and keep the old
startup-immediately-AIM behavior.

HORIZON persists after takeover/exit until a new tracker `ON`, a new authorized
mission, or disarming. A stale `mission_state=true` cannot resume an interrupted
mission after a manual takeover/OFF; it must become false before a new mission.
A `MISSION` trigger frame also requests FC OFFBOARD itself (see "Tracker
trigger" below), so the authorization arrives with the mission start.
Losing a target **does not leave MISSION**: pitch/yaw tracking decelerates to
zero and holds the current stabilized orientation. Missing/invalid/stale LOS is
logged. Real hardware also stops MISSION rates and suppresses camera pose
publication after 200 ms without valid gimbal feedback.

### MISSION command from drone_interceptor (2026-12-29)

In MISSION the guidance node can own the gimbal law and this node only executes it.
`drone_interceptor` publishes `quadrotor_msgs/msg/GimbalCommand` on
`/fpv/gimbal_command` at its control rate: a header stamp, `valid`, and `rate` in
rad/s about the camera FLU axes in the world (x roll right, y pitch down, z yaw
left), on top of the executor's own stabilisation against the body's rotation (the
vendor gimbal's lock; the simulator's world-held orientation). The pitch-only C20S
executes the y rate alone; the other axes read 0. While the command is fresh it is
the whole law: on a model with a roll or a yaw axis (C40D, C200T) the own law's
roll levelling and yaw line-of-sight tracking do not run, and a rate the message
leaves at 0 on a present axis is a commanded 0. The interceptor fills the pitch
rate alone, so the command is for the pitch-only C20S; do not turn its switch on
for a multi-axis model until the node commands every axis.

| Parameter | Code default | Meaning |
| --- | --- | --- |
| `gimbal.mission_command_from_interceptor` | false | true: MISSION executes the command while it is valid and younger than `gimbal.command_timeout`; otherwise (and with this false) MISSION runs the node's own LOS law. Both profile files carry true. |
| `gimbal.command_timeout` | 0.1 | Seconds since the command's own stamp; an older one is not executed. |

What the executor does with a command: absent axes zero; the per-axis limit
`gimbal.tracking_max_rate` with the axis ratios kept; the slew limit
`gimbal.tracking_max_accel`; no low-pass (the smoothing is the command author's).
Everything downstream of the law is the same for both sources: the C20S
roll-protection band, the 200 ms no-feedback stop, the one-sided MISSION window
gate, mechanical travel and the rate clamp. A mode change or a protection stop
zeroes the rate state but keeps the command, so it is re-applied, slewed from
zero, while it is still fresh. The external rates and the node's own law share
that rate state, so a change between the two is continuous. With the command
invalid, stale or absent the node's own LOS law runs at once (with a stale box it
decelerates to the hold described above). A message with a non-finite rate or a stamp ahead of the clock is rejected with a
throttled warning and leaves the previous command in force; a stamp of negative seconds (which
`rclcpp::Time` refuses with a `std::runtime_error`) is refused before that, the same way; the
rejection never reaches the executor's exception path on the node's single thread. The
target box stream (`/fpv/target_bbox`) takes the same refusal for a negative stamp: before it,
such a box ended the node with the FC link.
The transition is logged once each way, and the way back names its reason - decided under the
same lock as the step that ran the law (`stepMissionLaw`), never read back after it:
`MISSION gimbal: executing the guidance node's rate command` /
`MISSION gimbal: the guidance node's rate command is invalid (valid = false); own LOS law` (a
command message arrived within `gimbal.command_timeout` and says `valid = false`) /
`MISSION gimbal: no fresh rate command from the guidance node; own LOS law` (no message arrived
within the timeout, or the one that did was already older than it by its own stamp). A mode
change makes the next MISSION step that executes the command log again; a MISSION entered on
the own law logs nothing of the two. In the simulator a step inside the roll-protection
band runs neither law and logs nothing of the two - it logs `MISSION gimbal:
single-axis roll protection; the camera is held` - so a protection hold is not read
as a command dropout.

The bridge derives the target LOS from `/fpv/target_bbox` in every configuration:
the own law is the fallback, and it is the only law before the interceptor
publishes. The interceptor's own switch (`gimbal.command_enable` in drone_interceptor)
has been on in its main profile since 2026-12-30 (the user's decision; that profile is
the vehicle's), so a bridge of this version executes the command in MISSION by default
while the bench items below are still open for the vehicle; with a bridge
older than this command, or with `gimbal.mission_command_from_interceptor` false,
the interceptor warns once that nobody subscribes. Never put a forwarding relay
between this node and the gimbal.

Bench (2026-12-29, C20S fw38 on `/dev/ttyUSB0`, this node with the vehicle profile,
a fake FC, `test/gimbal_bench/mission_live.py --command-law 1.5`, the harness
acting as the guidance node): the 88/75/60/48/60 deg ladder converges within
0.03 deg of each target through the command path; a NaN rate, a stamp 1 s ahead
and a stamp of negative seconds are rejected (one line each) and the node stays on
target; with the stream withdrawn the node falls back and holds within 0.03 deg;
the MISSION window gate stops the camera at the mission's lower bound and lets it
back in. Rate steps through the same path: 50-100 ms to half the commanded rate; the three steps of
0.4-0.8 s travel 88-101 % of the commanded distance while the command lasts and 95-124 % once
the 1.5-5.4 deg of overrun after the stop is counted. Not measured: the vendor lock's
residual under base rotation (needs a hand on the base; at rest it held 60 deg
within 0.09 deg for 5 min), which decides the interceptor's
`gimbal.body_feedforward`.

For **both actuated backends**, `gimbal.pitch_hold` stays **positive nose-up**
(degrees above horizontal, HORIZON only). `gimbal.pitch_aim` (and the MISSION
window below) uses the **ROS FLU relative-pitch convention**: rotating the body
+X axis toward +Z is negative, so body FLU +Z (up) is **-90 deg**:

- AIM requests body-relative pitch **`-90 + pitch_aim`**. At offset zero, camera
  +X is parallel to body FLU +Z (up); a positive offset tips the boresight back
  from +Z toward the body nose (e.g. `pitch_aim=10` -> -80 deg = 80 deg up). It
  follows body motion and does not use `pitch_hold`. The setpoint is the
  camera's pitch relative to the body whatever the mount; only its mechanical
  travel clamp is converted into the joint domain through `gimbal.mount_rotation`.
- MISSION always requests **zero pitch/yaw LOS error**, independent of both
  offsets. During tracking the camera's pitch relative to the body is
  additionally bounded by the window
  **`[-90+pitch_mission_min, -90+pitch_mission_max]`** (same ROS FLU reference,
  continuous through the zenith). The bridge converts the two bounds into pitch
  joint angles through `gimbal.mount_rotation` and intersects them with
  mechanical travel: identity gives `[90-max, 90-min]`, the upright mount gives
  the same range shifted by -90 deg (`-20/45` -> joint `[-45, 20]`). The bound
  is a one-sided rate gate on a world-holding gimbal in both backends: it only
  zeroes commands that would leave the window, so the camera holds its line of
  sight and still follows a target that moves toward the inside, but it cannot
  correct back toward the outside until the joint is inside again. Travel
  limits can prevent full centering; unavailable axes are not commanded, and
  hardware rates cannot push farther outward at a bound.
- HORIZON alone uses `pitch_hold`, relative to horizontal, and is limited by the
  **mechanical travel only** (`pitch_travel_min/max`, joint domain; 2026-12-14). On
  the C20S the setpoint is clamped to the pitch the joint can reach for the current
  nose elevation and mount - joint = gimbal-IMU pitch − `mountBoresightElevationDeg`
  − nose elevation, so the reachable gimbal-IMU pitches are
  `[pitch_travel_min + mount + nose, pitch_travel_max + mount + nose]` - and when
  the encoder is at a stop with the setpoint still beyond it, the camera holds where
  it is instead of pushing (until that day the serial C20S HORIZON branch had no
  travel handling). The AirSim backend clamps the HORIZON pose to the joint travel
  the same way. The MISSION window does not apply in HORIZON.
  The vendor gimbal reports its pitch wrapped at ±180 deg, so a camera parked more
  than 90 deg past the zenith (joint beyond +90 deg on the upright mount) reads negative. AIM and HORIZON pick the turn toward the setpoint that
  stays inside the travel (`GimbalControl::turnToward`): when the short way in
  that reading would leave the travel, they take the other way round - AIM as
  before, HORIZON through a rate command instead of the angle servo, which would
  drive into the upper stop and be held there.

**The existing default pitch travel is [-135,+40] degrees** (nose-up-positive
joint domain, opposite sign to the ROS pitch above). Consequently the default
`pitch_aim=0` requests -90 (upright) but produces the reachable +40-degree AIM
setpoint and logs a warning. Do not enlarge real mechanical limits without
checking the device/drawing. `pitch_aim=50` requests +40; `pitch_aim=90`
recovers the former body-forward AIM direction. To test exact +Z alignment in
AirSim, the pitch joint must be able to reach it: `gimbal.pitch_travel_max>=90`
on the identity mount (and enough margin for the requested offset); the shipped
`sitl_parameters.yaml` is upright-mounted and has +Z at joint 0. Equal min/max retains the existing disabled-limit convention.

AirSim AIM uses the explicit joint angles without folding pitch into ZYX's
[-90,+90] branch. MISSION constraints use the vendor's yaw-roll-pitch joint order
and choose the nearest feasible orientation; looking along body +Z no longer
causes an Euler-angle flip or false single-axis roll-protection trigger.

Since 2026-12-14 the simulator's single-axis roll protection keys, in every
mode, on the same quantity as the vehicle (`cam_angle[0]`: the tilt of the
pitch axis, i.e. the camera's image-left axis, from horizontal — the body's
Y axis for the C20S, whatever the joint angle; the real gimbal reports the
base's -4 deg of roll at 95 and 110 deg of pitch). Before, HORIZON and AIM
took the ZYX Euler roll of the camera attitude, which is amplified within
about 10 deg of the world zenith and folds to 180 deg past it: a camera parked
overhead at a mission's end put HORIZON into the protection hold instead of
levelling it.

The fixed-mount strapdown convention below is unchanged; a physical fixed camera
cannot implement these actuated modes.

`gimbal.model` selects C20S (pitch), C40D (roll/pitch) or C200T (roll/pitch/yaw)
in hardware **and AirSim**. Absent axes remain body-coupled; a pitch-only gimbal
cannot correct a target's horizontal error. Both backends apply mechanical
limits and C20S roll-protection hysteresis. Exact horizon hold can be unreachable
at extreme body attitudes (the C20S then holds, under the roll protection) or
beyond the pitch travel (HORIZON then stops at the travel limit instead of
pushing against it). Mechanical/protection stops take priority over smoothing.

MISSION parameters (same YAML keys on both backends):

| Parameter | Default | Meaning |
| --- | --- | --- |
| `gimbal.tracking_gain` | 2.0 | Image-angle proportional gain, 1/s |
| `gimbal.tracking_max_rate` | 30.0 | Per-axis limit, deg/s; MISSION tracking, HORIZON leveling and AIM/HORIZON angle trajectories (absorbs the former `max_angle_speed`) |
| `gimbal.tracking_max_accel` | 90.0 | Per-axis command slew limit, deg/s² |
| `gimbal.tracking_filter_tau` | 0.15 | First-order commanded-rate filter, seconds |
| `gimbal.tracking_rate_feedforward` | 1.0 | Gain on ego-compensated LOS angular-rate feedforward (the value the vehicle and, since 2026-12-14, the simulator fly); 0 = angle feedback only |
| `gimbal.los_timeout` | 0.3 | Maximum LOS sample age, including transport delay, seconds |
| `gimbal.los_rate_tau` | 0.12 | Low-pass on the LOS rates, seconds (the trackers' `los.rate_filter_tau`) |
| `gimbal.mission_command_from_interceptor` | false | true: MISSION executes `quadrotor_msgs/msg/GimbalCommand` on `/fpv/gimbal_command` while valid and fresh, instead of the LOS law above. See "MISSION command from drone_interceptor". |
| `gimbal.command_timeout` | 0.1 | Maximum age of that command, measured from its own stamp, seconds |
| `camera.width_px`, `camera.height_px` | 640, 480 | Size in px of the images the tracker measures its boxes in. drone_interceptor's parameters, see "Camera intrinsics" |

The shared controller converts the spherical LOS derivatives through the
camera-frame LOS Jacobian before filtering/slew-limiting feedback and feedforward
together. Saturation scales the actuated rate vector uniformly to preserve its
correction direction; absent axes cannot consume the rate budget. Spherical LOS
derivatives are not directly assigned to gyro axes.
Mode transitions reset the LOS controller's rate history. Rate/acceleration/filter
parameters must be finite and positive; the tracking rate must not exceed 1500 deg/s.
Both parameter files carry the same tracking loop since 2026-12-14 (gain 2, 600 deg/s,
900 deg/s², filter 0.12 s, feedforward 1.0); the simulator yaml used to fly 150 deg/s and 600 deg/s² (rate
feed-forward 1.0, the node default), and the mission script's launcher overlay
140 deg/s with feed-forward 0.
`test/gimbal_mount_window_test.py` pins the two files to each other.

### Mode-transition motion limits

AIM and HORIZON are **targets**, not instantaneous camera poses. AirSim now
integrates a shared joint-angle trajectory using `tracking_max_rate` (deg/s)
and `tracking_max_accel` (deg/s²), with braking before reaching an angle target.
The trajectory state/velocity is retained across simulated AIM/HORIZON changes;
MISSION continues using a bounded rate law on the world-attitude
stabilization directly (the node's own LOS controller, or the guidance node's
command - a rate on top of the same stabilization, not a second servo), then
updates the trajectory state for the next angle mode. Applying a second joint
servo to MISSION would delay vehicle-motion compensation and can lose visual lock
during launch. Joint limits and roll-protection stops take priority over acceleration
continuity. Yaw wrap is handled along the shortest path when yaw limits are
disabled. Startup/reconnect seeds the trajectory from measured encoder angles.

The serial backend ramps FPV AIM angle commands from the actual joint encoders,
and C20S LOCK/HORIZON pitch commands from the actual absolute camera pitch;
these are different command reference frames. It does not send the final angle
step on mode entry. No angle trajectory advances without feedback, and stale
feedback (200 ms) stops motion with a zero real-speed command. Existing
MISSION rate-control and hardware protection semantics remain in effect.

Previously, AirSim's `simSetCameraPose` jumped directly to AIM/HORIZON targets,
so quaternion differentiation correctly reported thousands of deg/s for a
one-frame 80-degree jump. A physical gimbal cannot teleport: its reported gyro
comes directly from the protocol, not from differentiating reconstructed poses.
However, the same abrupt angle targets could still produce a real motor jerk;
the host-side angle ramps remove that step without assuming undocumented
firmware servo limits. Measured/simulated gyro data is **not clipped** to hide
motion. Rates are in the camera frame, so vehicle rotation can add to the
motor-relative rate cap; a rate above that cap alone is not proof of a servo
limit violation. Physical motor tracking, latency and acceleration still need
bench verification on the actual device.

Regression tests check both pose-derived angular speed and published gyro
through repeated AIM/MISSION/HORIZON changes, bounded serial angle commands,
settling, mechanical stops and stale-feedback behavior.

**AirSim setup:** set the controlled camera's
`"Gimbal": {"Stabilization": 0.0}` and restart the Play session. Otherwise
Unreal's built-in stabilization competes with `simSetCameraPose`, including
overriding AIM. The tracker example settings have been updated.

**Gimbal plant (2026-11-27):** also give the controlled camera
`"Gimbal": {"Stabilization": 0.0, "ServoTimeConstant": 0.02}` (seconds). With
it the simulator keeps the WORLD orientation that each `simSetCameraPose`
meant at the time of the call, following it through a first-order servo, as a
stabilizing gimbal does. Without it the camera is rigid in the airframe between
this node's 42 Hz commands and the body rotation drags it off its line of
sight (about 20 ms x pitch rate: 1-2 deg in the endgame of the interceptor
scenario, `drone_interceptor/tools/airsim_diag/camera_drag.py`).

**World camera orientations** (`airsim.world_orientation_commands: true`, off
by default; on in `sitl_parameters.yaml`): with it MISSION and HORIZON hand the
simulator the camera's world orientation (RPC `simSetCameraOrientationWorld`,
into that gimbal plant) instead of a relative pose. A relative pose is
interpreted against the airframe's pose when the call lands, while this loop
computed it from a pose read one or two RPC earlier, so the airframe's
rotation in between (10-15 ms x body rate) still went into the pointing:
measured as a lag of +5 ms (median, upper quartile +12 ms) with relative poses,
-2.6 ms (quartiles -2.8..-2.2) with world orientations, in the interceptor
scenario (2026-11-27, `drone_interceptor/tools/airsim_diag/camera_drag.py`).
With the airframe still, both paths put the camera in the same orientation;
with the airframe turning 15 deg between the read and the landing, a relative
pose is 15 deg off where this loop meant and a world orientation is not
(`gimbal_world_orientation_test`). AIM keeps sending relative poses.

Needs a simulator plugin with the RPC (cosys_airsim from 2026-11-27, and its
`libAirLib.a` rebuilt - see "Gimbal plant" in cosys_airsim
`docs/betaflight_sitl.md`). With an older plugin the loop logs
`AirSim gimbal API: simSetCameraOrientationWorld failed: ... could not find
function ...` every 2 s and the camera attitude stream stops: turn the
parameter off or update the plugin. (rpclib's own `what()` says only
"rpc::rpc_error during call"; the failed call and the server's text are logged
since 2026-11-27.) A misspelled `airsim.camera_name` or `airsim.vehicle_name`
shows the same way from simulator plugin 2026-11-30 on (`... simGetCameraInfo
failed: ... There is no camera 'x' on vehicle 'y'`); an older plugin crashed on
it.

Camera control uses `airsim.host/port/vehicle_name/camera_name`, preserves the camera's initial
body-relative position, and converts world ENU/FLU commands to relative NED/FRD
poses. Configure the tracker with matching endpoint/camera names.

### Tracker trigger (`/fpv/tracker_trigger`)

`std_msgs/msg/Header` frames drive the vision pipeline and the mission
lifecycle; the bridge both consumes and publishes them:

| frame_id | Published by the bridge when | Bridge reaction on receipt |
| --- | --- | --- |
| `ON` | FC **arming** edge (props spin up), or an AirSim RC preview pulse while disarmed | gimbal AIM request; tracker starts |
| `OFF` | FC **disarming** edge | gimbal abort; tracker + interceptor stop; **requests MANUAL** |
| `MISSION` | RC trigger pulse while vision/radar is locked and no mission runs | **requests OFFBOARD** |
| `DISMISS` | RC trigger pulse while a mission runs | interceptor cancels control, **tracker keeps running**; **requests MANUAL** |

The interceptor cancels interception control on either `OFF` or `DISMISS`;
`OFF` additionally stops the tracker (disarm edge), while `DISMISS` is the
pilot's stop pulse - vision stays up so a later pulse can re-trigger once
still locked.

Additionally, `/fpv/mission_state` falling `true -> false` (the interceptor
terminated) requests MANUAL as well, so host authority is released even if no
`OFF` frame is sent. The OFFBOARD/MANUAL requests are the same `mode_req`
transitions as the explicit `~/offboard` topic below - entering a mission no
longer requires the pilot's OFFBOARD aux switch.

While the FC is flying itself - the 0x12 mode flags carry `AUTOPILOT`,
`GPS_RESCUE` or `FAILSAFE` (one-key return, a flight plan, a failsafe) - the
companion stays out of its way. The bridge withdraws its OFFBOARD request,
drops the control command it had cached (whatever the guidance last asked
for, possibly full thrust) and caches no new one until the FC is back on
pilot modes; an RC trigger pulse is ignored and consumed, and a `MISSION`
trigger frame is refused. A mission started during a return could not fly
while the FC held the aircraft, but its control stream was live and took the
aircraft at the moment the pilot cancelled the return.
`gimbal_node_test.py::test_companion_steps_aside_while_fc_flies_itself`
checks this against the real node.

The RC trigger pulse is a `channel_trigger` channel (SITL default CH8/AUX4,
zero-based index 7) held **above 1900 for more than 0.5 s**; it is one-shot per
hold and re-arms when the channel drops below 1100. A pulse starts an idle
mission when vision is locked - or was locked within the last second
(`TRACKING_HOLDOVER_S`, 1.0 s, since 2026-11-09: the tracker's lost ->
re-initialize gap is 0.3-0.7 s; radar tracking counts as locked too) - and
dismisses a running one. A pulse without a lock (and none within that second)
is refused with a warning, and the refusal does not consume it: while the
channel stays high it is re-attempted every 0.5 s and starts the mission as
soon as the lock returns. It never toggles the tracker (arming edges own
tracker start/stop). The AirSim-only exception is a pulse while disarmed:
with `airsim.enabled=true` it publishes `ON` for non-arming vision/aim checks,
even if a lock is already present. It never publishes `MISSION` or requests
OFFBOARD while disarmed. `gimbal_node_test.py::test_rc_pulse_starts_and_stops_mission_only`
checks all of this against the real node.

### Target box and line of sight

MISSION tracking takes its target from `/fpv/target_bbox`
(`vision_msgs/msg/Detection2D`). A non-empty `header.frame_id` (`camera_frame`)
with a box means a target and `bbox.center` is its centre in px; an empty
`frame_id` is the trackers' "no target" detection. `header.stamp` is the time
of the image. `id = "reanchored"` marks the first box a tracker publishes after
re-anchoring it on its detector (a YOLO pull-back): the jump is not target
motion, so the rate filter starts over for that box, which the trackers also do
for their own `/fpv/target_los`.

Since 2026-11-30 the node derives the line of sight from the box itself and no
longer subscribes to `/fpv/target_los`. The derivation is a port of the tracker-side
estimator of the `drone_tracker` package (`target_los.h`, `rotation_history.h`; the port is
`include/target_los.h`, golden-tested against the same values) and holds for any tracker
that measures boxes in this camera:

| Quantity | Meaning |
| --- | --- |
| pitch | Of the ray `[1, -(u - cx)/fx, -(v - cy)/fy]` in camera FLU: `atan2(-z, hypot(x, y))`, rad, positive down |
| yaw | `atan2(y, x)` of the same ray, rad, positive left |
| pitch / yaw rate | Angle derivatives of the ray carried from the previous box into the current camera frame, low-passed with `gimbal.los_rate_tau`, rad/s |

The camera attitude of a box is the `/fpv/gimbal` sample **nearest to the box's
stamp**, taken from what this node itself publishes. That is the only derivation
a tracker without a capture-time pose has (a real camera has none); the simulator
tracker used to publish a LOS computed from the image's true capture pose, a
path a real camera never offers. The rates are spherical **LOS angle derivatives**,
not an IMU angular-velocity vector or a translational velocity: camera and
airframe **rotational** ego-motion is removed by rotating the previous ray into
the current camera frame before differentiating; vehicle translation remains
part of the relative target motion. The rate estimate starts over at zero for
the first box after a target loss, after a gap over 0.3 s between boxes, for a
box marked `reanchored`, and after a box the estimator cannot use. A tracker
that re-anchors without the mark (an older one) gets no restart: the jump then
enters the rate filter as motion for a few frames.

The gimbal holds (target invalid, throttled warning `Rejecting target box`)
for a box without any `/fpv/gimbal` sample, a repeated or non-increasing stamp,
a stamp ahead of the clock, a box older than `gimbal.los_timeout`, or a line of
sight outside the forward camera hemisphere.

The camera intrinsics are drone_interceptor's `camera.*` parameters and rules
("Camera intrinsics" below): the same names, the same derivation, the same refusals,
so both nodes are configured alike.

The trackers still publish `/fpv/target_los` (`geometry_msgs/msg/TwistStamped`:
`twist.linear.y/z` the same pitch/yaw, `twist.angular.y/z` the same rates,
`header.frame_id` `camera_flu` when valid); the acceptance mission script reads
it for its visual-target calibration (static-target missions only) and two
columns of its trajectory log. This node does not.

### Camera intrinsics

The same parameters and rules as drone_interceptor
(`InterceptorNode::resolve_camera_intrinsics`; the port is
`include/camera_intrinsics.h`, pinned to the same values and error texts by
`camera_intrinsics_test`):

| Parameter | Default | Meaning |
| --- | --- | --- |
| `camera.width_px`, `camera.height_px` | 640, 480 | Image size in px; both must be positive |
| `camera.fov_deg` | 0.0 | Horizontal field of view in degrees, in (0, 180): `fx = fy = (W / 2) / tan(fov / 2)`, principal point at the image centre. 0.0 = unset |
| `camera.intrinsics` | `[]` | The 9-element row-major K matrix `[fx 0 cx; 0 fy cy; 0 0 1]`, used directly; it takes precedence when both are set. Default `[]` = unset |

Exactly one source must be valid; otherwise the node refuses to start with
`camera intrinsics unresolved: set camera.fov_deg to a horizontal FOV in (0,180) or
camera.intrinsics to the 9-element row-major K matrix [fx 0 cx; 0 fy cy; 0 0 1]`. A
matrix needs 9 entries, a finite positive `fx`/`fy`, and a finite `cx`/`cy` inside
the image. A nonzero skew entry and a last row other than `[0 0 1]` are ignored with
a warning; there is no lens-distortion model. What was resolved is logged once:
`Camera intrinsics (fov_deg | intrinsics matrix): fx= fy= cx= cy= (WxH)`.

One difference from drone_interceptor: the bridge needs the intrinsics only for a
gimbal that tracks a target (serial gimbal, or the AirSim gimbal when
`airsim.gimbal_enabled` is true), because only the MISSION LOS law reads the box
(that law is the fallback behind the guidance node's gimbal command). With
a fixed-pitch strapdown camera or no gimbal at all the parameters are declared but
not required.

`parameters/sitl_parameters.yaml` carries the AirSim camera "0" (1536x960 at 72 deg,
as `airsim_tracker`'s `camera.fov_deg` / `camera.width_px` / `camera.height_px`);
`parameters/custom_link_parameters.yaml` the vehicle camera as width/height/fov
(1920x1200 at 71.51 deg, SC233HGS with a 4 mm lens: `fx = fy = 960 / tan(35.755 deg)`
= 1333.3; the former MV-IMX265M 960x960 matrix is kept as a commented line). It
must match the image the tracker measures its boxes in and the `camera:` block of
the interceptor's parameter file for the same vehicle (the node logs what it
resolved: `Camera intrinsics (fov_deg | intrinsics matrix): fx= fy= cx= cy=`).

### Fixed-pitch strapdown camera

When `airsim.enabled=false` and `gimbal_port=""`, the factory automatically
selects `StrapdownGimbal`, rather than disabling camera orientation publication.
Nonempty hardware ports still select XFrobot; AirSim selection is unchanged.

Set the shared `gimbal.pitch_hold` at startup. For strapdown it is in **degrees FLU**: positive points below
the body forward axis, negative points above it. Default is 0.0; the accepted
range is [-180,180]. For example, a camera tilted 20 degrees upward:

```bash
ros2 launch apm_bridge custom_link.launch.py pitch_hold:=-20.0
```

The hardware launch defaults to an empty gimbal port. The equivalent parameters
are `airsim.enabled: false`, `gimbal_port: ""`, and `gimbal.pitch_hold: -20.0`.
For an actuated gimbal, this parameter has the HORIZON-only meaning described
above, not a body-relative mount angle. Vendor sign conventions are unchanged.
The optional launch argument `pitch_hold` overrides this value only when set;
otherwise the YAML value is preserved. `gimbal.fixed_pitch` / `fixed_pitch`
have been removed; migrate them to `gimbal.pitch_hold` / `pitch_hold`.

Orientation uses `q_camera_ENU = q_vehicle_ENU * q_camera_body`, not addition of
Euler pitch angles. Body angular velocity/covariance are rotated into camera
FLU. The callback preserves the vehicle IMU sample timestamp and the existing
`/fpv/gimbal` frame/legacy-Euler contract. It publishes once per fresh vehicle
IMU update (normally 200 Hz), with no serial port, RPC call or extra worker.
Acceleration is marked unavailable because no camera accelerometer or
translation/lever-arm model is specified. Stopping waits for any in-flight
callback and prevents further publications until restarted.

## Preserved interfaces

For an opt-in captive three-axis rig experiment controlled by the zero-based
`tuning_channel` parameter (default 8 = CH9), see
[bench PID tuning](parameters/bench_pid_README.md) and
[the disabled-by-default parameters](parameters/bench_pid.yaml).
It never arms or saves the FC. ACRO start uses a bounded quaternion hold of the
captured starting orientation between rate-only trials. ANGLE start selects native
FC ANGLE closed-loop angle-step trials (yaw remains a rate test), with the existing
outer-loop settings fixed and recorded; it requires new firmware capability
`CMD_APPLY_PID args="angle" -> ANGLE OFFBOARD 1`. The raw ATTITUDE path encodes
roll/pitch targets in degrees and yaw in deg/s using `mode_req=3`; normal raw
BODY_RATES remains `mode_req=2`. ATTITUDE-mode `bodyrates.x/y` (reference-trajectory
feedforward per the ControlCommand contract) are not carried by `mode_req=3` - the FC
flies its pure angle-P loop; roll/pitch targets are bounded by the pid profile's
`angle_limit` (CLI, default 60) and optionally by `link.angle_limit_deg` (0 = off).
Mode feedback distinguishes `OFFBOARD|ANGLE`.
Actual PID application still uses a short, guarded zero-output window. It cannot
support an unbalanced rig after power loss or stopping. Runtime PID application
requires the matching firmware/service extension; ordinary CLI SET readback alone
is not proof that the running PID coefficients changed.

The existing `/fpv/control_command`, `/fpv/control_command_raw`, `/fpv/arm`,
`/fpv/low_level_feedback` and MAVROS-compatible telemetry interfaces are reused.
`/fpv/offboard` (`std_msgs/msg/Bool`, private name `~/offboard`) independently
requests OFFBOARD (`true`, custom-link `0x20 mode_req=2`) or manual control
(`false`, `mode_req=0`). The same mode requests are also issued automatically
by the tracker-trigger linkage described above (MISSION enters OFFBOARD,
OFF/mission-end releases it); both paths share one mode request. A request is
sent even without a fresh control command;
subsequent control/arm frames retain the requested mode. Mode requests do not
change the host arm bit, and do not keep stale control commands alive: maintain
a fresh control stream while in OFFBOARD. The actual result is reported by
`/mavros/state`, subject to firmware safety and pilot/Rescue arbitration.
The pilot's held OFFBOARD AUX switch takes priority over an API manual request.
After a pilot takeover or a pilot mode change during host control, re-issuing
`true` is enough to enter a new API session: the bridge automatically emits a
fresh `mode_req` 0->2 edge (a pending request is not defeated by incidental
pilot dial sweeps; the latch only applies while the host is actively
controlling).

```bash
ros2 topic pub --once /fpv/offboard std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /fpv/offboard std_msgs/msg/Bool "{data: false}"
```

### Telemetry timestamp monotonicity

`Client::handleFrame` maps every telemetry frame's FC `ts_us` onto the host wall
clock with the time-sync model (offset + skew fitted over the sync ring). Each
sync sample refits the model and a persistent outlier re-locks it, so with a real
FC (crystal drift up to +-7000 ppm) the mapped `hostUs` of a frame can be smaller
than that of the frame before it although the host clock itself did not move.
The node's telemetry callback (`client->setTelemetryCallback`) therefore passes
every frame through `TelemetryStampGuard` (`include/telemetry_stamp_guard.h`)
first:

- `hostUs` not below the last accepted value: processed as before.
- `hostUs` goes backwards and the local wall clock did not step relative to the
  monotonic clock (difference change <= 1 ms): the regression comes from the
  model, the frame is not processed (dropped) until the stamps pass the old
  baseline again. This also covers the switch from arrival-time stamps to
  model stamps when the first sync sample lands.
- `hostUs` goes backwards and the local wall clock did step (NTP step, manual
  time set): a genuine timeline change, the frame is accepted and the baseline
  moves with it.
- Safety valve: after 0.5 s (monotonic) of continuously dropped frames the next
  frame is accepted and re-baselines the guard, so a badly off model can never
  starve the telemetry.

The guard is applied only to the frames whose payload starts with the controller's
`ts_us` and whose stamp the node publishes (0x10, 0x11, 0x12, 0x14, 0x16, 0x17). The
motors frame 0x13 starts with motor data: the client reads those bytes as a
timestamp and maps them to an arbitrary instant, so letting it through the guard
poisons the baseline (first flight on 2026-11-26: 0.5 s of telemetry blacked out
every second once the motors ran).

The same bytes caused a worse problem one level down, in `Client::handleFrame`
itself: the timestamp mapping, the `last_ext_ts_us_` bookkeeping and the
"timeline went backwards = FC reboot" reset ran on the first 4 bytes of EVERY
frame. A motors frame with the motors at ~1211 us reads as `0xBD04BB04`, far
outside one second of the real clock, so the next timestamped frame "went
backwards" and reset the time-sync model - on every 0x13. With
`custom_link_motors_stream` on (the SITL default) and sync at 1 Hz the model was
valid for about one frame a second and every published stamp was the arrival
time (the stamps in the recordings of 2026-11-26 have the arrival jitter, 0.6 ms
standard deviation on a 5.4 ms period). `custom_link/frame_time.h` restricts the
mapping to the frames that really start with `ts_us` (`test/frame_time_test.cpp`).

Dropped frames are counted in the periodic `Custom link: ... stamps dropped N`
diagnostics line. A frame that merely passes the old baseline again after a drop
is a normal accept; only a re-base for a real clock step or the starvation valve
logs a (throttled) warning. Link (re)establishment resets the guard.
`test/telemetry_stamp_guard_test.cpp` covers these cases.

### Simulator attitude increments (`/fpv/attitude_increment`)

Simulator sessions only. When the simulator moves the body in one step without a
twist (launcher-tray ground lock, kinematics lock), the AirSim plugin hands the
missed rotation to the FC as a DATED attitude increment (0x21 trailer). The FC
inserts it into its attitude solution at that attitude time and announces it in a
`0x17` frame (`PayloadAttitudeInc`: `at_us`, and the rotation as a vector in
0.01 deg in the body axes of `at_us`). The bridge republishes it unchanged on
`/fpv/attitude_increment` (`geometry_msgs/Vector3Stamped`, rad). Its stamp is
`at_us` mapped onto the host clock: the client maps the first 4 bytes of every
frame, and in this frame they are the attitude time, so the stamp lies a few ms
BEFORE the latest IMU message - by design. A consumer that integrates the
`/mavros/imu/data` gyro on its own (the guidance node's strapdown attitude)
inserts the rotation at that time between its own integration steps; adding it
to the current attitude leaves part of the rotation behind in a roll-pitch
manoeuvre. The frame does not go through `TelemetryStampGuard`: its stamp is an
attitude time, not a sample time. See
`drone_interceptor/src/attitude_increment_inserter.h`.

### CLI read/write service (`/fpv/cli`)

`quadrotor_msgs/srv/CliCommand` exposes the firmware settings table over the
custom link (`0x24` up / `0x15` down, chunked responses) through the same
engine the serial CLI and `MSP2_CLI_SETTING` use - identical name matching,
range validation and `"name = value"` response text. `CMD_GET`/`CMD_SET`
round-trip a setting (SET replies with the readback), `CMD_INFO` returns the
metadata block (`pgn`, `type`, min/max or lookup `values`, `default`)
reassembled from any number of 56-byte chunks, `CMD_BIND_RX` puts the
receiver into pairing mode (the serial CLI's `bind_rx`; CRSF/SRXL2/SPI) and
replies `"binding..."`, and `CMD_SAVE` persists the RAM config to flash
(what `MSP_EEPROM_WRITE` does) - by default followed by an FC reboot like
the serial CLI's `save` (the link drops and reconnects; pass `noreboot` to
persist without rebooting). SAVE is refused while armed. FC-side failures arrive as
`ok=true, status=ERR` with the text (`SET FAILED`, `NOT FOUND`, ...); local
failures (link down, `timeout`, `chunk gap`, `length mismatch`, bad request)
as `ok=false` with `error`. Writes are RAM-only (CLI `set` without `save`)
and revert on reboot; there is no armed guard, matching MSP - do not hold the
service responsible for what you set in flight.

With `cli.bind_rx_on_connect: true` the node sends `bind_rx` automatically
each time the link to the FC comes up (once per connection) and logs the FC's
confirmation - enable it temporarily when pairing a new transmitter/receiver,
keep it off otherwise so every power-up does not interrupt reception.

```bash
ros2 service call /fpv/cli quadrotor_msgs/srv/CliCommand \
    "{cmd: 0, args: 'failsafe_delay'}"
ros2 service call /fpv/cli quadrotor_msgs/srv/CliCommand \
    "{cmd: 1, args: 'failsafe_delay = 20'}"
```

The service uses rclcpp's deferred-response pattern: the executor callback
only queues the request and a dedicated worker thread blocks on the link
response (`cli.timeout_s`, default 3 s), so a slow or timing-out call never
stalls control/telemetry callbacks. Requests are serialized (the firmware
keeps one in-flight response stream, last request wins); more than 8 queued
requests get an immediate `busy` reply.

On SIGINT the node stops the link's CLI before it wakes and joins that worker
thread (`Client::stopCli()`): a request in flight - the `motor_idle` read sent
when the link comes up, a `/fpv/cli` call the worker is waiting on, the
connect-time bind - fails at once with `client stopping` instead of holding the
exit for the rest of its timeout, requests still waiting in the queue are
answered `node shutting down`, and a request issued after the stop does not go on
the wire. Before 2026-12-30 the destructor joined the worker first, so a bridge
killed while a request was in flight stayed alive until that request timed out (up
to `cli.timeout_s`, 3 s by default); with the FC silent the read is in flight for
3 of every 8 s. The other waits at exit are the link's own and short (the
reader's read and the sender's period, tens of milliseconds; up to about 0.5 s
longer while the link is down and the reader waits between reconnect attempts).
Tests: `cli_exit_test` (the real node against a fake FC that never answers one
request; the exit must come well within 2.5 s of SIGINT - 0.16 s measured - for
the link-up read, a `/fpv/cli` call and the bind) and `custom_link_cli_stop_test`
(the client on an in-process transport).

Normal collective thrust is mass-normalized acceleration (m/s2); raw collective
is BF normalized throttle. Arming, OFFBOARD, watchdog, pilot takeover and
time synchronization retain the real custom-link client's semantics.
Raw collective throttle is shaped by an EMA filter followed by a linear
ramp (acceleration/deceleration slew limiting) before it goes on the wire:
`link.throttle_ramp_up_s` / `link.throttle_ramp_down_s` are the full-scale
0->1 / 1->0 ramp times in seconds (defaults 1.0 s / 0.5 s, i.e. at most +1%
throttle per 10 ms at the default 100 Hz rate for the up direction), and
`link.throttle_ema_window` is the EMA window in control cycles
(alpha = 2/(N+1), default 10, ~45 ms time constant at 100 Hz; < 2 disables
the filter). This gives the motor rotor and propeller time to build RPM and
back-EMF, taming the current spike and bus-voltage sag of a step throttle
command, and limits regenerative braking current on fast throttle chops.
Setting all three to 0 restores passthrough. The shaper only affects the
raw channel (`~/control_command_raw`); the force channel keeps its thrust
model output untouched so the shaping never enters the outer thrust loop,
and `MOTOR_DIRECT` bench commands pass through unshaped (step throttle is
the measurement stimulus). The ramp base resets to zero on the disarm edge
and on the command-timeout invalidation edge (in both cases the wire carries
only neutral idle throttle afterwards, so the base is truthful and the next
session or recovery stream spools from idle instead of jumping back to the
pre-gap value). The base snaps to the current command on force/motor-direct
boundary crossings (continuity, no dip), and on the first shaped command
after a node start while the FC is already armed and reporting in-air
(mid-flight bridge restart: the motor state is genuinely unknown, so a
near-zero ramp would be more dangerous than a step). Between edges the
elapsed dt is capped at five control cycles, so a stalled timer cannot
advance the ramp by a accumulated gap.
`link.control_rate` sets both the latest-command cache push rate and the
custom-link control-frame transmit rate at startup. Periods use nanosecond
resolution, including for fractional frequencies; invalid rates fail explicitly.
Command timeout behavior is unchanged.
When `baro_compensation` is enabled, its factor is
`(pressure_pa / 101325.0) * (273.15 / (273.15 + temperature_c))`, using measured
FC pressure and temperature, not an ISA estimate derived from altitude.
This is the air density ratio relative to 101325 Pa and 0 C. Requested
physical force is divided by this ratio BEFORE the motor polynomial and
spin correction; the inverse mapping multiplies the recovered force by it.
Lower pressure or higher temperature therefore increases the required
throttle, rather than reducing it. The motor curve must use the same
reference density; recheck its calibration before real flight.
Temperature initially defaults to 20 C. Zero pressure retains the previous
factor; temperature at or below absolute zero retains the previous temperature.
Both invalid readings are logged.

Gyro/acceleration/attitude/state/RC/GPS/battery data all come from the firmware's
custom telemetry; none are inferred through MSP or AirSim state APIs.
`/fpv/altitude` exposes the **0x11** altitude (meters) for calibration.
The RC channels and link quality are mirrored on `/mavros/rc/in`
(`mavros_msgs/msg/RCIn`, best effort) from the **0x11** stream at 100 Hz;
`rssi` carries the FC's RC link quality, **0..100** (hardware: the rx RSSI
source, e.g. CRSF LQ; simulator: 100 while RC frames are fresh, 0 after the
feeder stops). The RC trigger pulse
(`channel_trigger`) defaults to CH8/AUX4, zero-based index 7, in the SITL
parameters; see "Tracker trigger" above for its mission start/stop semantics.

The **only** AirSim RPC is `simGetCameraInfo`. Camera FRD/NED orientation is
converted to FLU/ENU; `/fpv/gimbal` preserves the hardware heading-relative
Euler slots in `orientation_covariance[0:3]`. Angular velocity is derived from
successive camera poses, and marked unavailable until two poses arrive.
Camera API failure is logged and does not stop custom-link flight telemetry.

## Landed state (`/mavros/extended_state`)

`landed_state.h` derives `landed_state` from the barometric altitude of the
medium frames (about 100 Hz) and publishes it with every slow frame (10 Hz):
`ON_GROUND` whenever the FC is disarmed, otherwise a debounced verdict. The
state machine is the original one. The height above the ground reference must
stay at or above `landed.airborne_altitude` for `landed.takeoff_confirm_time`
to declare `IN_AIR` (climbing at ≥ 0.05 m/s, or 0.2 m above the threshold), and
at or below `landed.landing_altitude` with a vertical speed under 0.35 m/s for
`landed.landing_confirm_time` to return to `ON_GROUND`. The ground reference is
the filtered height of the last disarmed frame, frozen when the FC arms. The
interceptor node reads the state once, at its MISSION trigger: `ON_GROUND`
there arms the launch boost. `/fpv/altitude` always carries the FC's original
barometric altitude (absolute in the simulator).

The inputs were changed on 2026-12-08 (the simulator's barometer carries
independent noise of about 0.23 m per 20 Hz environment frame):

- `landed.altitude_ema_window`: EMA window of the height in medium frames
  (`alpha = 2/(N+1)`, the convention of `link.throttle_ema_window`; 1 = no
  filtering). While the craft is not known to be armed, a jump of more than 2 m
  between two consecutive raw samples (a simulator reset, the craft put back)
  reseeds the filter. A height step of 0.3–2 m at most about 0.7 s before
  arming still leaves part of the filter's lag frozen as the reference (with
  the simulator's 100-frame window; about 0.1 s, upward steps only, with the
  real vehicle's 20-frame window).
- `landed.vertical_speed_window`: difference span of the vertical speed in
  seconds (0 = consecutive frames, the original behaviour). On the simulator
  the frame-to-frame speed is noise of about 2 m/s: the landing condition was
  unreachable and `IN_AIR` stayed until disarm.
- `landed.ground_reference_from_disarmed` (real vehicle): the height is taken
  relative to the last disarmed frame instead of the FC's own barometric zero
  (where the FC was powered on or last zeroed). The simulator always did;
  the real vehicle had no reference before. A launcher tray 0.7 m or more
  above that place no longer reads `IN_AIR` at every trigger. Without a
  disarmed frame (bridge started with the FC armed) it falls back to the FC's
  zero, as before. In the simulator the reference is always required: until a
  disarmed frame was seen the state is `UNDEFINED`.

The reference is retaken on every disarmed frame, wherever the craft is, on
both vehicles: "on the ground" means "where the FC was last disarmed". After
an in-air disarm and re-arm the state is therefore `ON_GROUND` at altitude
until the next disarm. The real vehicle's previous code happened to return
`IN_AIR` there (0.7 m or more above its zero); an in-air disarm is not a
landing.

Until 2026-12-07 the simulator profile ran 0.10 / 0.05 m with a 20-frame EMA
and the frame-to-frame speed. Armed and parked on the launcher, about 5% of
the flights were declared `IN_AIR` (79 flights: acceptance 0/22, latch 1/22,
fast 1/18, user 3/17; the launcher keeps tracking the target after arming and
lifts the craft 2–6 cm) and the interceptor flew them without the launch
boost. With the values now in the profiles, the unit test's Monte Carlo has
no such flight in 20000 simulator flights armed for 6.2 s and none in 3000
armed for 156 s; with the real-vehicle profile's parameters and 0.08 m of
white noise on every medium frame it has none in 1000. The real barometer is
not modelled there: it updates far slower than the medium frames (the EMA
reduces white noise to roughly a quarter, less at low update rates) and its
vibration and drift are not measured.

Every change of state is one line in the bridge log (`Landed state -> ...`,
with the height and the speed behind it), and the `Tracker Triggered :
MISSION` line carries the state at the trigger. `landed_state_test`
(`colcon test`) pins the detector against the previous code, the definitions
above and the simulator's noise; `landed_state_test --stats` prints the rates.

### Bench check of the real-vehicle settings

The real-vehicle settings have unit tests only. Before the first field launch,
props off: power up (or zero) the FC on the floor, wait 15 s, then put the
craft on a bench at least 1 m above that spot, so that `/fpv/altitude` reads
about +1 m. Start the bridge, the interceptor and the tracker before arming,
the interceptor with `launch.enable:=true`.

1. Bridge start: `Landed-state detection: ... (height above the disarmed
   reference); altitude EMA over 20 frame(s); vertical speed over a 0.30 s
   window`, then `Landed state -> ON_GROUND`.
2. Arm. No further `Landed state ->` line for at least 60 s at idle, and
   `/mavros/extended_state` is 1 throughout. Note the idle peak-to-peak of
   `/fpv/altitude` (the unit tests assumed 0.08 m of white noise).
3. Trigger MISSION. The bridge line reads `landed ON_GROUND, baro height`
   within ±0.1 m `above the disarmed reference` while `/fpv/altitude` still
   reads about +1 m; the interceptor logs `Ground launch detected` and, with
   the craft standing still, `Launch boost ended at ... at the timeout`.
4. Fallback: relaunch the bridge while the FC is armed. Within 0.5 s:
   `Landed state -> IN_AIR (baro height 1.0x m above the FC's baro zero ...)`.
   A trigger reads `landed IN_AIR` and the interceptor logs `Landed state at
   the trigger: IN_AIR`; disarming returns `ON_GROUND`.

The bench cannot show landing detection (offline: `ON_GROUND` 1.2–1.5 s after
touchdown), vibration in flight, or the in-air re-arm case above. For the
first field launches: craft on the tray and the bridge running before arming,
and count `Ground launch detected` per flight.

## Motor RPM feedback

`/fpv/motor_rpm` publishes `std_msgs/msg/Float32MultiArray` at 100 Hz from the
firmware's **0x16** ESC telemetry stream. The FC converts bidirectional DShot
eRPM (Bluejay-class ESCs) to mechanical RPM itself using its `motor_poles`
setting, so the bridge passes values through unchanged: `data[i]` is motor `i`
mechanical RPM and motors without the valid bit (bidir DShot off, or no eRPM
frame yet) publish **NaN** — distinguish that from a true 0 RPM stop with
`isnan`. Requires the custom-link firmware with `0x16` support; older firmware
simply never publishes. `test/hw_custom_link_rpm_test.py` uses the same frames
directly over serial for props-off OFFBOARD control-chain verification, while
`test/hw_control_command_test.py` exercises the full ROS path (launches the
bridge via `custom_link.launch.py`, arms through `/fpv/arm` +
`/fpv/offboard`, drives `/fpv/control_command` collective-thrust/rate steps
and checks the QuadX differential signs against `/fpv/motor_rpm`). Note that
with the arm level held the 0x20 stream keeps OFFBOARD engaged, where the
firmware bypasses motor stop: motors idle-spin from the moment arming
succeeds until disarm.

## GPS local odometry

`/fpv/odom` publishes `nav_msgs/msg/Odometry` with sensor-data QoS (best effort),
driven by the firmware's new **0x14** telemetry stream at **100 Hz**. No MSP or
AirSim pose API is used for odometry. Both the FC firmware and bridge must be
updated; older peers ignore the new message ID without affecting other streams.
The payload is now 64 bytes, including ARM heading; the former 62-byte form is
rejected rather than interpreted with an invented heading.

The successful ARM edge captures both a GPS origin and the horizontal heading
for this flight. In `header.frame_id="odom"`, **X follows the initial ARM heading,
Y points left, Z points up**, and position is in meters. This is a fixed,
heading-aligned local frame, not compass ENU and not the current body frame.
The firmware keeps its ENU fusion/navigation coordinates unchanged; the bridge
rotates position, orientation and pose covariance by the inverse ARM yaw.
`child_frame_id` uses `imu.frame_id` (`base_link` by default).
ROS requires twist in the child frame, so velocity and its covariance remain
body **FLU**, with angular rates in rad/s. The captured heading is present in
every packet, allowing correct interpretation even when the bridge connects
after ARM or after the aircraft has turned.
FC Kalman position/velocity covariance accompanies each sample; unknown IMU
uncertainty is represented conservatively, not as a zero-uncertainty estimate.

Publication requires an armed FC, a fresh GPS **3D FIX**, an origin captured
with 3D FIX at ARM, and valid/fresh XY and Z fusion. For NMEA, a checksum-valid
GSA sentence with fix type 3 is required; GGA's general fix flag alone is not
treated as 3D. UBX already requires a valid FIX_3D. Sensor source settings are
respected (GPS-only, barometer, rangefinder, optical flow); no fresh fused
solution means no fabricated odometry.

Before ARM and after disarming there is no odometry. GPS loss pauses it; recovery
retains the original ARM position and heading even if the internal XY estimator
recaptures its own reference. Re-arming creates a new position/heading origin. If ARM occurred without
3D FIX, this flight remains without odometry even after GPS acquisition: re-arm
with 3D FIX to establish the requested ARM origin. No automatic TF is published.

Wire layout (64-byte payload; all fields little-endian):

| Field | Type | Units |
|---|---|---|
| `ts_us` | uint32 | FC sample time, mapped by custom-link time sync |
| `flags`, `origin_id` | uint16 each | validity bits; increments at every ARM |
| `position_cm[3]` | int32 | ARM-relative East, North, Up |
| `velocity_cms[3]` | int16 | ENU cm/s |
| `attitude_cdeg[3]` | int16 | same FLU attitude / North yaw as 0x10 |
| `gyro_dps_x10[3]` | int16 | FLU angular velocity, 0.1 deg/s |
| `position_variance[3]` | float32 | ENU diagonal, m2 |
| `velocity_variance[3]` | float32 | ENU diagonal, (m/s)2 |
| `arm_yaw_cdeg` | int16 | yaw captured at ARM, 0.01 deg CCW from North |

Flags `0x01/0x02/0x04/0x08` mean GPS 3D FIX / ARM origin / valid estimate /
armed. The bridge requires all four and rejects malformed payloads/covariance.
The stream adds about 7.1 kB/s to the custom-link downlink.

Validation (ports 5761/5763 must be free; uses an isolated EEPROM and synthetic
custom-link IMU/GPS/RC input, without flying UE or changing the real EEPROM):

```bash
# In the Betaflight checkout:
make TARGET=SITL
make EXTRA_FLAGS=-Werror test_custom_link_unittest test_position_estimator_unittest
# In this package, with the rebuilt ROS workspace sourced:
python3 test/sitl_odometry_test.py --binary /path/to/betaflight_SITL.elf
ros2 topic echo /fpv/odom --qos-reliability best_effort
```

The regression measures wire and ROS rates against 100 Hz (+/-5%), checks
ARM-heading pose/FLU twist transformations and covariance, GPS loss/recovery,
position/heading reset at re-arm, and
GPS acquisition only after ARM. SITL TCP output is drained only by the dyad
worker to avoid cross-thread stream-buffer corruption at the added data rate.

AirSim's synthetic magnetometer models 2 degrees east declination: calibrate the
simulation EEPROM with `mag_declination=20` (0.1 degree units). Otherwise the
heading frame is about 2 degrees away from true GPS ENU, creating an apparent
cross-axis displacement proportional to forward distance. This is not a
hardware compass preset. See the Betaflight checkout's
`src/test/sitl/airsim_compass.cfg` and `airsim_odom_hold_test.py` for native
POS HOLD/ALT HOLD truth-versus-odometry validation.

## Propulsion model (quadratic_thrust_model_manual.md)

Collective force commands (`~/control_command`, `collective_thrust · mass` = F_req)
are converted to throttle exactly as quadratic_thrust_model_manual.md §4 specifies, in
[`quadratic_thrust_model.h`](include/quadratic_thrust_model.h) (Python mirror and
§3 fitting pipeline: [`scripts/propulsion_model.py`](scripts/propulsion_model.py)):

- **Model** — standard-state total thrust over the throttle duty `u`:
  `F_std(u) = a3·u³ + a2·u² + a1·u` (zero intercept), standard state
  `V_ref = lipo_cells·3.7 V` (6S: 22.20 V), `T0 = 273.15 K`, `P0 = 101325 Pa`.
  `u` is the DShot duty; Betaflight's collective `c` maps to it as
  `u = u_idle + (1 − u_idle)·c`, where `u_idle` is the FC `motor_idle`
  (default 550 = 5.5 %). `u_idle` is therefore not a parameter: on every link-up
  (and after a `/fpv/cli` `SET motor_idle`) the bridge reads it with the CLI
  `get motor_idle`, and it rejects force commands until it has it. The bridge
  sends `c = (u − u_idle)/(1 − u_idle)`.
- **Step 1** — `F_std_target = F_req·(P0/P)·(T/T0)` from the 0x11 baro
  (`baro_compensation`; factor 1 until the first sample).
- **Step 2** — Newton-Raphson on `a3u³ + a2u² + a1u − F_std_target = 0`
  (≤ 4 iterations, 1e-5, projected to [0, 1.2]). The initial guess is a cubic
  fit of the inverse function over the valid range `[u_idle, 1]` in
  `w = sqrt(F/F(1))` — exact for quadratic or linear thrust, < 2e-3 otherwise —
  so Newton usually converges in one step.
- **Step 3** (`voltage_compensation`) — bus voltage and current from 0x12,
  first-order low-pass at `voltage_lpf_hz` (2–5 Hz, default 3), voltage floored
  at `lipo_cells·2.0 V` (6S: 12 V). With `r_eq` and a calibrated current model:
  `u_cmd = (u_std·V_ref + (I − I_std)·R_eq)/V` with the three-term current model
  `I_std = ((k_i3·F + k_i2)·F + k_i)·F` (2026-11-12: the single linear
  `k_i·F` form is U-shaped in `I/F` on bench data — ~2.7 A/N at idle, ~1.2 at
  12 N, ~1.9 at full thrust — biasing `I_std` by 20–30 % at verification
  operating points; `k_i2`/`k_i3` default 0 = linear);
  otherwise `u_cmd = u_std·V_ref/V`.
- **Step 4** — `u = clip(u_cmd, u_idle, 1.0)`; `F_req ≤ 0.001 N` → `u_idle`
  (= collective 0, the FC idle).

```yaml
motor_parameters:      # paste the block produced by thrust_test_node
  a3: …                # N
  a2: …                # N
  a1: …                # N; dF/du > 0 on [u_idle,1] and F_std(u_idle) > 0 are enforced
  r_eq: …              # Ω, identified on the bench (0 = first-order step 3)
  k_i: …               # A/N, linear term of I_std(F) (all current terms 0 = first-order step 3)
  k_i2: …              # A/N², quadratic term (2026-11-12; 0/absent = linear, old YAML compatible)
  k_i3: …              # A/N³, cubic term
voltage_lpf_hz: 3.0
```

The node rejects invalid calibrated-model parameters (non-finite, negative
`r_eq`, a current model that goes negative on the calibrated thrust range, bad
`v_ref`/`v_min` ranges) at startup; the curve gate
(`dF/du > 0` and `F_std(u_idle) > 0` on the commandable window `[u_idle, 1]`,
where `u_idle` is the FC `motor_idle` — sub-idle dips of convex-prop fits are
accepted) is re-validated once the FC motor_idle is read, and force commands
are rejected until it passes. Any other `motor_parameters` key (legacy `A..D`,
`n`, `thrust_limit`, `spin_k`, `vbat_*`,
or `u_idle`/`motor_idle`, which come from the FC) is rejected at startup. With all-zero
`a3..a1` (uncalibrated) it starts but drops force commands;
`~/control_command_raw` still works, which is what the calibration tools use.
Non-finite `collective_thrust` or body rates are dropped as well.

## Bench thrust test (quadratic_thrust_model_manual.md §2–§3)

`thrust_test_node` runs the whole-craft pull test on a load cell and fits the
model above. **The shipped hardware parameters are uncalibrated placeholders:
run this test before flying with force commands.**

Inputs: `/current_weight` (`[weight_kg, stable_weight_kg]`, ≥ 10 Hz, e.g.
`scale_reader_node` for a DT30X), `/mavros/battery` (V, I), `/fpv/motor_rpm`
(bidirectional DShot), `/fpv/static_pressure`, `/fpv/temperature_baro`, and the
FC `motor_idle` via `/fpv/cli` (u_idle: duty of collective 0 and of the idle
cooldown; recorded in the result, not written as a parameter).

The control stream is **MOTOR_DIRECT by default** (0x20 mode_req=1: pure
collective, the FC bypasses the PID differential - bench vibration at high
throttle cannot excite the rate loop; the tool enables the FC-side
`custom_link_motor_direct` gate via `/fpv/cli` for the run and reverts it on
exit; old firmware without the setting falls back to BODY_RATES with a
warning). `--rates` forces the classic BODY_RATES (zero rates) mode;
`--attitude` switches to ATTITUDE with orientation echo (keeps thrust constant
while tilted). Procedure (§2.2, all adjustable): tare before arming, then duty
steps `u = 0.05, 0.10 … 1.00` (20 steps); each step lasts 2.5 s — the first
0.5 s is discarded, every stream is averaged over the remaining 2.0 s into one
point `(u, V, I, RPM1..4, F, P, t)`; after each step with `u ≥ 0.70` the motors
return to idle for 5.0 s. A scale reading below `--critical-weight` (lift-off)
or an unexpected disarm aborts safely; collected points are still written.

Fit (§3): environment normalization `F0 = F·(P0/P)·(T/T0)`; RMS RPM; least
squares `u·V = (1/K_v*)·RPM_rms + R_eq·I`; standard-voltage thrust
`F_std = F0·((u·V_ref − I_std·R_eq)/(u·V − I·R_eq))²` with
`I_std = I·(V_ref/V)²` (first-order `(V_ref/V)²` when RPM/current are
missing); zero-intercept cubic by **relative-error weighted** normal equations
(`w = 1/max(F_std, 1 %·F_max)`, 2026-11-12: the unweighted fit is dominated by
the high-thrust end and sags +4…24 % below `u ≈ 0.3`, biasing the §4 inversion
high exactly where the verification levels sit; an unconstrained `a1 < 0` is
pinned to 0 — near-origin dips are fit artifacts, and F ≈ a1·u < 0 is
non-physical); monotonicity check (`dF/du > 0` on `[u_idle, 1]` plus
`F_std(u_idle) > 0` — the gate window uses the FC `motor_idle` read at
start-up — and a data-level thrust-deadband rejection: any sampled positive
duty with measured `F_std ≤ 0` means the thrust onset sits above the sampled
range and the model form is invalid); the current model `I_std(F_std)` is a
three-term through-origin polynomial `(k_i, k_i2, k_i3)` by least squares of
`I_std` on `F_std` (falls back to linear on < 4 points or a non-physical fit).
Output: CSV with raw and normalized values, `*_result.yaml` with the measured
`tare_kg`, a ready-to-paste `motor_parameters` block (written only if the check
passes), and a PNG. **After the fit, the tool verifies the calibration on the
scale itself** (§4 online inversion): it first idles the motors for
`--verify-cooldown` (default 10 s — the scan ends hot with a sagged battery,
and the inversion uses the live voltage/current), then requests a few expected
thrusts (levels at 35/55/75 % of `min(F_std(u_max)/env, (tare −
critical-weight − 0.3 kg)·g)` — capped both by the calibrated domain in the
request frame and by the scale lift-off safety line, each level ≥ 0.5 N =
5× the ~0.1 N scale resolution; verification is skipped with a recorded reason
if the battery settled below 3.5 V/cell — V/I telemetry on a deeply sagged
pack is not representative of the thrust sampling window), computes the
throttle from the live temperature/pressure/voltage (and current, averaged
over the same window as the thrust), measures the actual pull and compares the
error (≤ 2 % is a pass; results land in the result's `verification` block,
`--no-verify` disables).

```bash
# real stand, 6S, host takes OFFBOARD via the link (the default; use --no-offboard
# to leave OFFBOARD with a pilot holding the BOXOFFBOARD switch):
ros2 run apm_bridge scale_reader_node --ros-args -p port:=/dev/ttyUSB0 &
ros2 run apm_bridge thrust_test_node --lipo-cells 6 --output-dir /tmp
```

**AirSim / SITL** — no barometer, voltage sag, RPM or current sensor. Use
`--no-env-comp --no-voltage-comp` (pairs with `baro_compensation` /
`voltage_compensation: false` in the node); the host takes OFFBOARD through the
link by default. Missing RPM is recorded as NaN and `R_eq` identification is
skipped. AirSim thrust is linear in the duty, which the model represents
exactly (`a1` only).

```bash
ros2 run apm_bridge thrust_test_node --no-env-comp --no-voltage-comp \
  --yes --output-dir /tmp
```

`motor_check_node` is a props-off link/arm/throttle smoke test (no scale
needed). Like `thrust_test_node` it defaults to the MOTOR_DIRECT (mode_req=1)
control mode - enabling `custom_link_motor_direct` on the FC via `/fpv/cli` for
the run and reverting it on exit - so bench vibration does not reach the rate
PID; `--rates` forces the classic BODY_RATES mode. After ARM it holds zero
throttle for `--post-arm-delay` s (default 3) before applying the requested
thrust, letting the ESCs/FC settle at idle before the thrust load.

## SITL motor calibration (flight pulses)

The shipped [sitl_parameters.yaml](parameters/sitl_parameters.yaml) model comes
from 42 steady-state FC samples measured in the AirSim/UE simulation on
2026-10-10 (seven collective levels 0.08–0.50, two repeats;
[sitl_motor_calibration.csv](parameters/sitl_motor_calibration.csv)), fitted
with the quadratic_thrust_model_manual.md model over the duty `u = 0.055 + 0.945·collective`
(SITL `motor_idle` 550; new `--collect` runs read it via `/fpv/cli` and record it
in the CSV `u_idle` column, which `--fit` uses):

```text
F_std(u) = -1.39108 u^3 - 0.55109 u^2 + 89.8761 u   [N]
R^2 = 0.99998, max throttle error = 0.0016, 2 kg hover collective = 0.1732
```

After changing motors, physics or PWM endpoints, run an experiment with the
SITL launch **running**, the vehicle disarmed and other ROS controllers stopped:

```bash
ros2 run apm_bridge sitl_motor_calibration \
  --parameters src/apm_bridge/parameters/sitl_parameters.yaml \
  --collect /tmp/sitl_thrust.csv --output /tmp/sitl_fitted.yaml
ros2 launch apm_bridge sitl.launch.py parameters:=/tmp/sitl_fitted.yaml
```

The script uses ROS raw commands and arming, hence **only the custom protocol**
for flight. It hovers at 4 m, applies short pulses and logs FC-timestamped
FLU specific acceleration, quaternion, altitude and throttle. Force is
`mass * acc_body_up`, already gravity-inclusive; adding another g would be
incorrect. The script rejects stale data, contact/tilt and excessive fit
residuals, then lands and requests confirmed disarming. Use an empty/open
simulation scene; it does not reset the simulator or use high-level AirSim APIs.
The hover controller fuses FC inertial acceleration and noisy raw barometric
altitude in a vertical estimator; the recorded acceleration used for fitting
is not filtered or pressure-compensated.
Pulses last 0.30 s and only the final 0.06 s is sampled, allowing the firmware's
acceleration filter and command transport to settle. The maximum accepted
inverse-model residual is 0.01 throttle; transient samples are not used.
Landed-state detection is described under "Landed state"; `/fpv/altitude`
retains the original absolute FC barometric altitude.

Offline refitting (writes a standalone YAML with both compensations disabled):

```bash
ros2 run apm_bridge sitl_motor_calibration \
  --parameters src/apm_bridge/parameters/sitl_parameters.yaml \
  --fit /tmp/sitl_thrust.csv --output /tmp/sitl_fitted.yaml
```

Before arming, the script verifies `airsim.enabled=true`, checks mass/gravity
against the running node and rejects other control publishers.

### Tests

`colcon test` covers the model: `quadratic_thrust_model_test` (C++ runtime,
including agreement with the quadratic_thrust_model_manual.md §5 reference C code and a closed-loop
check on a physical plant), `thrust_model_test` (Python mirror),
`thrust_test_fit_test` (SOP schedule, §3 pipeline, closed loop < 1 % thrust
error) and `sitl_bridge_test`. End-to-end runs against a sourced workspace:
`python3 test/thrust_test_offline_test.py` (fake bridge + physical plant, no
hardware) and `python3 test/sitl_thrust_test.py --binary
<betaflight>/obj/betaflight_SITL` (Betaflight SITL + synthetic scale).

## Real-physics validation (2026-10-10)

The AirSim/UE custom-link chain passed calibrated mass-normalized takeoff,
2 m hover, roll/pitch/yaw rate tracking, landing and confirmed disarming.
Measured hover height was 2.063 m with 0.062 m/s vertical speed.
Roll/pitch response gains were 0.986/0.987; positive/negative yaw gains were
0.975/0.992. Armed zero-throttle correctly reported ON_GROUND, flight reported
IN_AIR, and landing returned ON_GROUND.

Motor fitting achieved R2=0.9999806 with a maximum throttle residual of 0.0016002.
Both AirSim-enabled and hardware-only builds passed; `colcon test` reported
9 tests with zero failures. Flight control used only ROS/custom-link messages;
AirSim ground-truth APIs were used solely for independent observation.

## Moving-flight gimbal validation (2026-10-12, historical behavior)

The measurements below predate the body-+Z AIM / zero-centered MISSION revision:
they tested the former body-forward AIM and MISSION `pitch_hold` image offset.
They are retained as historical evidence, not claimed as live validation of the
revised defaults. The script now verifies the limited `-90 + pitch_aim` AIM
reference and zero-centered MISSION; its `--pitch-aim` defaults to **90**
explicitly so the existing ground target remains visible (level boresight). For zero-offset
upward AIM, supply an airborne/visible target; the script will not fabricate LOS
for a target behind the camera.

`test/airsim_gimbal_flight.py` owns a temporary SITL/bridge and clones the tuned
EEPROM rather than changing the original. The live UE/Cosys-AirSim vehicle flies
a continuous horizontal trajectory at approximately 3.5 m, using ROS body-rate
and collective commands over custom-link only. No high-level AirSim flight
control, synthetic FDM/IMU data, or vehicle pose teleportation is used.

Prerequisites: an idle running BetaFlight Play session, camera 0 at 1536x960 /
72-degree scene FOV with built-in stabilization disabled, a sourced ROS
workspace, the Cosys-AirSim Python SDK, and free TCP ports 5761/5763/5764.
The Copter must be resting on the ground and the TargetDrone actor (the geometric
target of the MISSION stage) parked inside the MISSION window as seen from it,
20 to 110 deg above the nose (2026-12-14: 60 m ahead and 47 m up, 38 deg); a
fresh Play session has neither, both aircraft fall through the world until they
are placed (the mission script does that itself).
The script uses isolated ROS domain **173** by default, waits for real 1-g
sensor data before initializing its flight estimator, then lands and confirms
disarming and restoration of its configured ground AIM reference before stopping
its processes.

```bash
# From the apm_bridge package directory:
source /opt/ros/jazzy/setup.bash
source ../../install/setup.bash
python3 test/airsim_gimbal_flight.py \
  --binary /path/to/betaflight/obj/main/betaflight_SITL.elf \
  --eeprom /path/to/betaflight/eeprom.bin \
  --model C20S --pitch-aim 90.0 --pitch-hold 10.0 --output /tmp/gimbal-c20s-run
# Repeat with --model C200T and a DIFFERENT output directory.
```

Both models passed the declared pose/tracking criteria while continuously moving
(100% of evaluated samples above 0.2 m/s; median horizontal speeds 0.78-0.94 m/s;
minimum height 3.29 m in the latest reported runs). These runs predate
2026-11-30: the MISSION numbers were taken with the LOS the simulator tracker
published from the image's capture pose, before the node started deriving it from
the box and the nearest `/fpv/gimbal` sample; they have not been re-measured since:

| Measurement (P95, degrees) | C20S | C200T |
| --- | ---: | ---: |
| AIM camera/body orientation error | 0.184 | 0.075 |
| MISSION LOS pitch error relative to +10-degree offset | 0.689 | 0.756 |
| MISSION LOS yaw error | Not actuated | 1.833 |
| HORIZON world pitch error relative to +10 degrees | 0.044 | 0.026 |

Whole-stage MISSION camera pitch/yaw rate P99 values were 10.65/4.76 deg/s
(C20S) and 16.85/21.83 deg/s (C200T). The controller's 30 deg/s per-axis command
limit is covered by regression tests, but it is not an absolute bound on
individual RPC pose-difference samples: the latest C200T run included one
42.94 deg/s pitch sample over 27 ms. The same event averaged 30.00 deg/s over
54 ms and 25.61 deg/s over 82 ms, consistent with discrete pose updates and
asynchronous observation. Strict instantaneous rendered-motion limiting is
therefore not certified by this test. `result.json`'s `passed` flag refers to
the declared P95 pose/LOS and P99 rate criteria, not an absolute sample maximum.

This exercise caught and fixed a missing spherical-LOS-to-body rate conversion.
The off-center/roll-coupled Jacobian and absent-axis rate-budget cases now have
regression tests. Both AirSim-enabled and hardware-only builds passed; the
bridge's six test groups and the tracker's seven tests passed.

The target source is the actual scene's **TargetDrone actor-origin reference
point**, projected with live camera poses into the `/fpv/target_bbox` box from
which the node derives the LOS. It is not the visible mesh's bbox centroid, and this test
does **not** certify YOLO/NanoTrack acquisition or physical RC takeover. HORIZON
is exercised by exiting MISSION without stopping aircraft motion.

Each output directory contains `result.json`, timestamped `flight.csv`, cloned
EEPROM/configuration, process logs, and actual `AIM.png`, `MISSION.png` and
`HORIZON.png` frames. Yellow marks the image center; green marks the projected
geometric reference (which need not coincide with the visible mesh centroid).
The live-flight script is manual and is not run by `colcon test`.
