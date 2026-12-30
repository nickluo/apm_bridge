#!/usr/bin/env python3
"""gimbal.pitch_mission_min/max and gimbal.pitch_aim are the camera's pitch relative to the body;
the bridge converts them into pitch-joint bounds through gimbal.mount_rotation. Pin both parameter
files to that contract with a model of the conversion (GimbalConfig::mountBoresightElevationDeg,
missionJointMinDeg/MaxDeg, aimTargetDegrees in src/gimbal.cpp).

2026-12-14: the bounds were not converted, so on the vehicle's upright mount (joint zero = camera
along body +Z) the window -20/70 selected the joint range [20, 110] - the rear sector - the AIM
joint -10 sat below it, and in MISSION every correction toward a target below the boresight was
zeroed. On the real gimbal 97 of 97 such samples commanded zero; reproduced in the simulator
(target 19-21 deg off the boresight against 5 deg for the identity mount).
"""

import math
from pathlib import Path

import yaml

PARAMETERS = Path(__file__).resolve().parents[1] / "parameters"
VEHICLE = PARAMETERS / "custom_link_parameters.yaml"
SIMULATOR = PARAMETERS / "sitl_parameters.yaml"


def gimbal_of(path):
    return yaml.safe_load(path.read_text())["custom_link_bridge"]["ros__parameters"]["gimbal"]


def boresight_at_zero(gimbal):
    """Deg: the boresight's elevation in the body X-Z plane at joint zero (mount's first column)."""
    rows = gimbal.get("mount_rotation", [1, 0, 0, 0, 1, 0, 0, 0, 1])
    return math.degrees(math.atan2(rows[6], rows[0]))


def joint_window(gimbal):
    """Pitch-joint bounds of the MISSION window, intersected with travel (nose-up-positive)."""
    offset = boresight_at_zero(gimbal)
    lower = max(90.0 - gimbal["pitch_mission_max"] - offset, gimbal["pitch_travel_min"])
    upper = min(90.0 - gimbal["pitch_mission_min"] - offset, gimbal["pitch_travel_max"])
    return lower, upper


def aim_joint(gimbal):
    """Pitch joint of the AIM setpoint (90 - pitch_aim above the nose), clamped to travel."""
    return min(max(90.0 - gimbal["pitch_aim"] - boresight_at_zero(gimbal), gimbal["pitch_travel_min"]),
               gimbal["pitch_travel_max"])


def test_vehicle_window_is_the_front_sector_in_the_joint_domain():
    """-20/45 is the camera's pitch relative to the body from 45 deg above the nose (max 45) to
    20 deg past the zenith (min -20); on the upright mount that is joint [-45, 20], and the AIM
    joint (-10: 80 deg above the nose) lies inside it."""
    gimbal = gimbal_of(VEHICLE)
    assert gimbal["pitch_mission_min"] == -20.0 and gimbal["pitch_mission_max"] == 45.0
    assert boresight_at_zero(gimbal) == math.degrees(math.atan2(1.0, 0.0))            # camera up at joint zero
    assert joint_window(gimbal) == (-45.0, 20.0)
    assert aim_joint(gimbal) == -10.0
    lower, upper = joint_window(gimbal)
    assert lower < aim_joint(gimbal) < upper


def test_simulator_flies_the_same_mount_travel_and_window_as_the_vehicle():
    """Since 2026-12-14 the simulator's bridge flies the vehicle's installation, travel and window:
    a joint-domain gimbal number means the same thing in simulation and on the vehicle."""
    vehicle, simulator = gimbal_of(VEHICLE), gimbal_of(SIMULATOR)
    for key in ("mount_rotation", "pitch_travel_min", "pitch_travel_max", "pitch_mission_min",
                "pitch_mission_max", "pitch_aim"):
        assert simulator[key] == vehicle[key], key
    # 0 == 0.0, so the value comparison above cannot tell the literals apart: the type matters
    # in BOTH files (the vehicle's is the one the real node loads; integer literals there crash
    # it at startup)
    for name, gimbal in (("vehicle", vehicle), ("simulator", simulator)):
        assert all(type(value) is float for value in gimbal["mount_rotation"]), \
            f"{name} mount_rotation elements must be float literals (integers are an integer_array for the bridge)"
    assert joint_window(simulator) == joint_window(vehicle)


def test_simulator_flies_the_vehicles_tracking_loop():
    """Since 2026-12-14 the simulator's MISSION tracking loop is the vehicle's: same gain, rate
    cap, acceleration cap, filter, LOS timeout and rate feedforward (1.0, stated in both files).
    Before: 150 deg/s and 600 deg/s^2 in this yaml (feed-forward 1.0, then only the node default)
    and 140 deg/s with feed-forward 0 in the mission script's launcher overlay, against the
    vehicle's 600 deg/s and 900 deg/s^2."""
    vehicle, simulator = gimbal_of(VEHICLE), gimbal_of(SIMULATOR)
    for key in ("tracking_gain", "tracking_max_rate", "tracking_max_accel", "tracking_filter_tau",
                "los_timeout", "los_rate_tau"):
        assert simulator[key] == vehicle[key], key
    assert simulator["tracking_rate_feedforward"] == vehicle["tracking_rate_feedforward"] == 1.0
    assert (simulator["tracking_max_rate"], simulator["tracking_max_accel"],
            simulator["tracking_rate_feedforward"]) == (600.0, 900.0, 1.0)
    # The MISSION rate command the guidance node (drone_interceptor) publishes on
    # /fpv/gimbal_command: both profiles take it (the C++ default is off), with the same freshness
    # window (gimbal.command_timeout, s) - a joint rate means the same thing in simulation and on
    # the vehicle.
    for key in ("mission_command_from_interceptor", "command_timeout"):
        assert simulator[key] == vehicle[key], key
    assert vehicle["mission_command_from_interceptor"] is True
    assert vehicle["command_timeout"] == 0.1
