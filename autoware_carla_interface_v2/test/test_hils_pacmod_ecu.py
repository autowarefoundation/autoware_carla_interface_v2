# Copyright 2026 Tier IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The simulated PACMod: what it obeys, what it reports, and its frames."""

import math
import os
import re

import pytest
import yaml

from autoware_carla_interface_v2 import hils_pacmod_ecu
from autoware_carla_interface_v2.hils_pacmod_ecu import SHIFT_FORWARD
from autoware_carla_interface_v2.hils_pacmod_ecu import SHIFT_PARK
from autoware_carla_interface_v2.hils_pacmod_ecu import SHIFT_REVERSE
from autoware_carla_interface_v2.hils_pacmod_ecu import PacmodEcu
from autoware_carla_interface_v2.hils_pacmod_ecu import SteeringGear

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "hils")
PACMOD_DBC = os.path.join(CONFIG, "pacmod.dbc")
VEHICLE_DBC = os.path.join(CONFIG, "hils_vehicle.dbc")


def command(ecu, now, accel=0.0, brake=0.0, wheel=0.0, rate=5.0, shift=SHIFT_FORWARD, enable=True):
    for name, fields in (
        ("ACCEL_CMD", {"COMMAND": accel}),
        ("BRAKE_CMD", {"COMMAND": brake}),
        ("STEERING_CMD", {"POSITION": wheel, "ROTATION_RATE": rate}),
        ("SHIFT_CMD", {"COMMAND": shift}),
    ):
        assert ecu.on_command(name, {"ENABLE": int(enable), **fields}, now)


def driving():
    """An enabled unit in forward gear at t = 0.1."""
    ecu = PacmodEcu()
    ecu.on_ignition(True)
    command(ecu, 0.0, brake=0.7)
    ecu.step(0.0)
    command(ecu, 0.1)
    ecu.step(0.1)
    return ecu


def reported(ecu, now):
    return dict(ecu.reports(now))


def test_a_car_starts_disabled_in_park_and_held():
    ecu = PacmodEcu()
    ecu.on_ignition(True)
    actuators = ecu.step(0.0)
    assert (actuators["Throttle"], actuators["Brake"]) == (0.0, 1.0)
    reports = reported(ecu, 0.0)
    assert reports["GLOBAL_RPT"]["PACMOD_SYSTEM_ENABLED"] == 0
    assert reports["SHIFT_RPT"]["OUTPUT_VALUE"] == SHIFT_PARK


def test_commands_without_enable_are_not_obeyed():
    ecu = PacmodEcu()
    ecu.on_ignition(True)
    command(ecu, 0.0, accel=0.3, enable=False)
    assert ecu.step(0.0)["Throttle"] == 0.0
    assert reported(ecu, 0.0)["ACCEL_RPT"]["ENABLED"] == 0


def test_other_frames_of_the_bus_are_passed_over():
    ecu = driving()
    assert not ecu.on_command(None, None, 0.2)
    assert not ecu.on_command("ACCEL_RPT", {}, 0.2)


def test_enabled_pedals_reach_the_car_and_the_reports():
    ecu = driving()
    command(ecu, 0.12, accel=0.25)
    actuators = ecu.step(0.12)
    assert (actuators["Throttle"], actuators["Brake"]) == (0.25, 0.0)
    reports = reported(ecu, 0.12)
    assert reports["GLOBAL_RPT"]["PACMOD_SYSTEM_ENABLED"] == 1
    assert reports["ACCEL_RPT"]["OUTPUT_VALUE"] == 0.25


def test_a_command_that_stops_arriving_disables_and_brakes():
    ecu = driving()
    command(ecu, 0.2, accel=0.3)
    ecu.step(0.2)
    actuators = ecu.step(0.5)
    assert (actuators["Throttle"], actuators["Brake"]) == (0.0, ecu.manual_brake)
    reports = reported(ecu, 0.5)
    assert reports["ACCEL_RPT"]["ENABLED"] == 0
    assert reports["ACCEL_RPT"]["COMMAND_TIMEOUT"] == 1
    assert reports["GLOBAL_RPT"]["USR_CAN_TIMEOUT"] == 1


def test_it_shifts_only_at_standstill_with_the_brake_on():
    ecu = driving()
    ecu.on_vehicle_state({"Speed": 3.0, "Steer": 0.0, "YawRate": 0.0})
    command(ecu, 0.2, brake=0.7, shift=SHIFT_REVERSE)
    ecu.step(0.2)
    assert ecu.shift == SHIFT_FORWARD
    ecu.on_vehicle_state({"Speed": 0.0, "Steer": 0.0, "YawRate": 0.0})
    command(ecu, 0.3, brake=0.0, shift=SHIFT_REVERSE)
    ecu.step(0.3)
    assert ecu.shift == SHIFT_FORWARD
    command(ecu, 0.4, brake=0.7, shift=SHIFT_REVERSE)
    assert ecu.step(0.4)["Reverse"] == 1


def test_the_steering_wheel_turns_no_faster_than_the_commanded_rate():
    ecu = driving()
    command(ecu, 0.2, wheel=3.0, rate=5.0)
    ecu.step(0.2)
    assert ecu.wheel_target == pytest.approx(0.5)
    # Left-positive on PACMod, right-positive in CARLA.
    assert ecu.step(0.3)["Steer"] < 0.0


def test_the_steering_gear_is_pacmod_interfaces_and_inverts():
    gear = SteeringGear()
    for tire in (-0.5, -0.05, 0.0, 0.2, 0.6):
        for speed in (0.0, 4.0, 12.0):
            assert gear.tire(gear.wheel(tire, speed), speed) == pytest.approx(tire)


def test_the_steer_command_turns_the_tires_as_commanded():
    ecu = driving()
    wheel = ecu.gear.wheel(0.2, 0.0)
    command(ecu, 0.2, wheel=wheel, rate=100.0)
    # CARLA turns the MKZ's front wheels 70 degrees at full steer.
    assert -ecu.step(0.2)["Steer"] * math.radians(70.0) == pytest.approx(0.2)


def test_no_parameter_is_overwritten_by_vehicle_info():
    # The launch file gives the node vehicle_info.param.yaml for the wheels.
    with open(hils_pacmod_ecu.__file__) as source:
        declared = set(re.findall(r'\bp\("(\w+)"', source.read()))
    vehicle_info = {
        "wheel_radius", "wheel_width", "wheel_base", "wheel_tread", "front_overhang", "rear_overhang",
        "left_overhang", "right_overhang", "vehicle_height", "max_steer_angle"}
    assert declared & vehicle_info == {"wheel_radius", "wheel_tread"}


def test_the_ignition_going_off_forgets_the_session():
    ecu = driving()
    ecu.on_ignition(False)
    ecu.on_ignition(True)
    assert ecu.shift == SHIFT_PARK
    assert not ecu.enabled("ACCEL", 0.1)


def test_wheel_speeds_give_back_the_speed_as_pacmod_interface_reads_it():
    ecu = driving()
    ecu.on_vehicle_state({"Speed": 5.0, "Steer": 0.0, "YawRate": 0.3})
    wheels = reported(ecu, 0.1)["WHEEL_SPEED_RPT"]
    assert (wheels["REAR_LEFT"] + wheels["REAR_RIGHT"]) / 2 * ecu.wheel_radius == pytest.approx(5.0)
    assert wheels["REAR_RIGHT"] > wheels["REAR_LEFT"]  # turning left


# ------------------------------------------------- frames, as pacmod3 reads them
def _i16(data, k):
    return int.from_bytes(data[k:k + 2], "big", signed=True)


def test_the_reports_are_encoded_as_pacmod3_decodes_them():
    hilspy = pytest.importorskip("hilspy")
    ecu = driving()
    command(ecu, 0.12, accel=0.25, wheel=1.0)
    ecu.on_vehicle_state({"Speed": 5.0, "Steer": 0.1, "YawRate": 0.0})
    ecu.step(0.12)
    frames = {}
    with hilspy.open("mem://pacmod-rpt", f"dbc:{PACMOD_DBC}") as tx, hilspy.open("mem://pacmod-rpt") as rx:
        for name, fields in ecu.reports(0.12):
            tx.send(name, fields)
            frame = rx.recv(timeout=1.0)
            frames[frame.id] = bytes(frame.data)
    assert set(frames) == {0x10, 0x200, 0x204, 0x22C, 0x228, 0x230, 0x407}
    assert frames[0x10][0] == 0x01  # GlobalRptMsg: enabled, nothing else
    accel = frames[0x200]  # SystemRptFloatMsg
    assert accel[0] == 0x01 and _i16(accel, 5) / 1000 == pytest.approx(0.25)
    steering = frames[0x22C]
    assert _i16(steering, 5) / 1000 == pytest.approx(ecu.wheel, abs=1e-3) and ecu.wheel < 0
    assert frames[0x228][3] == SHIFT_FORWARD  # SystemRptIntMsg
    assert frames[0x230][3] == 1  # no turn signal
    assert _i16(frames[0x407], 4) / 100 * ecu.wheel_radius == pytest.approx(5.0, abs=0.01)


def test_the_commands_are_decoded_as_pacmod3_encodes_them():
    hilspy = pytest.importorskip("hilspy")
    with hilspy.open("mem://pacmod-cmd") as tx, hilspy.open("mem://pacmod-cmd", f"dbc:{PACMOD_DBC}") as rx:
        tx.send(hilspy.Message(
            id=0x12C, data=bytes([0x05]) + (-1500).to_bytes(2, "big", signed=True) + (5000).to_bytes(2, "big")))
        steering = rx.recv(timeout=1.0)
        tx.send(hilspy.Message(id=0x104, data=bytes([0x01]) + (700).to_bytes(2, "big")))
        brake = rx.recv(timeout=1.0)
        ecu = driving()
        for can_id, value in ((0x128, SHIFT_FORWARD), (0x130, 1)):
            tx.send(hilspy.Message(id=can_id, data=bytes([0x01, value])))
            message = rx.recv(timeout=1.0)
            assert message.fields["COMMAND"] == value  # a number, not a name
            assert ecu.on_command(message.name, message.fields, 0.2)
    assert steering.name == "STEERING_CMD"
    assert steering.fields["ENABLE"] == 1 and steering.fields["CLEAR_OVERRIDE"] == 1
    assert steering.fields["POSITION"] == pytest.approx(-1.5)
    assert steering.fields["ROTATION_RATE"] == pytest.approx(5.0)
    assert (brake.name, brake.fields["COMMAND"]) == ("BRAKE_CMD", pytest.approx(0.7))


def test_the_actuators_fit_the_cars_frame():
    hilspy = pytest.importorskip("hilspy")
    ecu = driving()
    command(ecu, 0.12, accel=0.25, wheel=1.0)
    sent = ecu.step(0.12)
    with hilspy.open("mem://car", f"dbc:{VEHICLE_DBC}") as tx, hilspy.open("mem://car", f"dbc:{VEHICLE_DBC}") as rx:
        tx.send("ActuatorCmd", sent)
        got = rx.recv(timeout=1.0)
    assert got.fields == pytest.approx(sent, abs=1e-4)


def test_the_two_bridge_configurations_differ_only_in_the_vehicle_and_the_camera():
    plain, pacmod = (
        yaml.safe_load(open(os.path.join(CONFIG, name)))
        for name in ("scenario-hils.yaml", "scenario-hils-pacmod.yaml"))
    assert pacmod.pop("commands") == {"mode": "control"}
    plain.pop("commands")
    for config in (plain, pacmod):
        config["devices"].pop("vehicle_can")
    pacmod["devices"].pop("traffic_light_camera")
    assert pacmod == plain


def test_no_can_id_is_used_twice_on_the_bus():
    ids = []
    for name in ("pacmod.dbc", "hils_vehicle.dbc", "tamagawa_imu.dbc"):
        with open(os.path.join(CONFIG, name)) as dbc:
            ids += [int(line.split()[1]) for line in dbc if line.startswith("BO_ ")]
    assert len(ids) == len(set(ids))


def test_the_camera_info_is_the_bridges_camera():
    with open(os.path.join(CONFIG, "scenario-hils-pacmod.yaml")) as config:
        camera = yaml.safe_load(config)["devices"]["traffic_light_camera"]["sensor"]["attributes"]
    with open(os.path.join(CONFIG, "traffic_light_camera_info.yaml")) as info:
        info = yaml.safe_load(info)
    width, height = camera["image_size_x"], camera["image_size_y"]
    focal = width / 2 / math.tan(math.radians(camera["fov"]) / 2)
    assert (info["image_width"], info["image_height"]) == (width, height)
    assert info["camera_matrix"]["data"] == pytest.approx([focal, 0, width / 2, 0, focal, height / 2, 0, 0, 1])
