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

"""Client-side vehicle interface conversions (no CARLA, no ROS)."""

import math

import pytest

from autoware_carla_interface_v2.vehicle_interface import GEAR_DRIVE
from autoware_carla_interface_v2.vehicle_interface import GEAR_PARK
from autoware_carla_interface_v2.vehicle_interface import GEAR_REVERSE
from autoware_carla_interface_v2.vehicle_interface import ackermann_values
from autoware_carla_interface_v2.vehicle_interface import blinker_reports
from autoware_carla_interface_v2.vehicle_interface import steering_report_value
from autoware_carla_interface_v2.vehicle_interface import velocity_report_values


def test_control_becomes_ackermann_with_carla_steering_sign():
    values = ackermann_values(0.2, 5.0, -1.5, 0.3, GEAR_DRIVE)
    assert values == {
        "steer": pytest.approx(-0.2),
        "steer_speed": 0.0,
        "speed": 5.0,
        "acceleration": 1.5,
        "jerk": pytest.approx(0.3),
    }


def test_reverse_and_park_set_the_target_speed():
    assert ackermann_values(0.0, 2.0, 1.0, 0.0, GEAR_REVERSE)["speed"] == -2.0
    assert ackermann_values(0.0, -2.0, 1.0, 0.0, GEAR_REVERSE)["speed"] == -2.0
    assert ackermann_values(0.0, 2.0, 1.0, 0.0, GEAR_PARK)["speed"] == 0.0


def test_velocity_report_is_in_base_link():
    # Heading +y in CARLA (90 deg yaw): forward = (0, 1, 0), right = (-1, 0, 0).
    longitudinal, lateral, heading_rate = velocity_report_values(
        (0.5, 3.0, 0.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), 10.0
    )
    assert longitudinal == pytest.approx(3.0)
    assert lateral == pytest.approx(0.5)  # moving to CARLA -x = the vehicle's left
    assert heading_rate == pytest.approx(-math.radians(10.0))


def test_steering_report_averages_front_wheels_and_flips_sign():
    assert steering_report_value([10.0, 20.0]) == pytest.approx(-math.radians(15.0))
    assert steering_report_value([]) == 0.0


def test_blinker_reports():
    left, right = 0b01, 0b10
    assert blinker_reports(0, left, right) == (1, 1)
    assert blinker_reports(left, left, right) == (2, 1)
    assert blinker_reports(right, left, right) == (3, 1)
    assert blinker_reports(left | right, left, right) == (1, 2)


def test_on_control_releases_latched_hand_brake_before_ackermann():
    import threading
    from types import SimpleNamespace
    from unittest.mock import MagicMock

    from autoware_carla_interface_v2.vehicle_interface import ClientSideVehicleInterface

    iface = ClientSideVehicleInterface.__new__(ClientSideVehicleInterface)
    iface._gear = GEAR_DRIVE
    iface._lock = threading.Lock()
    iface._carla = SimpleNamespace(
        VehicleControl=lambda **kw: SimpleNamespace(**kw),
        VehicleAckermannControl=lambda **kw: SimpleNamespace(**kw),
    )

    hand_brake_state = {"latched": True}
    ego = MagicMock()
    ego.get_control.side_effect = lambda: SimpleNamespace(hand_brake=hand_brake_state["latched"])

    def _apply_control(ctrl):
        hand_brake_state["latched"] = ctrl.hand_brake

    ego.apply_control.side_effect = _apply_control
    iface._ego = ego

    msg_zero = SimpleNamespace(
        lateral=SimpleNamespace(steering_tire_angle=0.0),
        longitudinal=SimpleNamespace(velocity=0.0, acceleration=0.0, jerk=0.0),
    )
    msg_go = SimpleNamespace(
        lateral=SimpleNamespace(steering_tire_angle=0.1),
        longitudinal=SimpleNamespace(velocity=3.0, acceleration=0.5, jerk=0.0),
    )

    # Standstill command must not release the handbrake.
    iface._on_control(msg_zero)
    assert ego.apply_control.call_count == 0
    assert ego.apply_ackermann_control.call_count == 1

    # First non-zero command sends hand_brake=False (gear=1 to bypass client dedup)
    # without clobbering it with apply_ackermann_control on the same tick.
    iface._on_control(msg_go)
    assert ego.apply_control.call_count == 1
    sent = ego.apply_control.call_args[0][0]
    assert sent.hand_brake is False
    assert sent.brake == 0.0
    assert sent.gear == 1
    assert ego.apply_ackermann_control.call_count == 1

    # Once cleared, subsequent commands apply Ackermann control normally.
    iface._on_control(msg_go)
    assert ego.apply_control.call_count == 1
    assert ego.apply_ackermann_control.call_count == 2
    assert ego.apply_ackermann_control.call_args[0][0].speed == pytest.approx(3.0)
