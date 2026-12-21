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

"""A simulated PACMod for HILS: the drive-by-wire unit between Autoware and the car.

With ``vehicle_interface:=pacmod`` (launch/autoware_hils.launch.xml) Autoware
drives through the vehicle stack of a real car: raw_vehicle_cmd_converter,
pacmod_interface, the pacmod3 driver and ros2_socketcan. This process is the
unit at the other end of the CAN. It

- reports the state of the simulated car (``VehicleState`` of
  config/hils/hils_vehicle.dbc, from scenario-hils) in PACMod's frames
  (config/hils/pacmod.dbc), and
- executes PACMod's commands on the car's actuators (``ActuatorCmd``), which
  the bridge applies to the ego as CARLA's ``VehicleControl``.

As the unit does, it obeys a command only while its ENABLE is set and it keeps
arriving, shifts only at standstill with the brake on, and turns the steering
wheel no faster than ROTATION_RATE. Without a command the safety driver has
the car, who here holds the brake. Overrides and faults are not simulated.
"""

from dataclasses import dataclass
from dataclasses import field
import math
import time

SHIFT_PARK, SHIFT_REVERSE, SHIFT_NEUTRAL, SHIFT_FORWARD, SHIFT_LOW = range(5)
TURN_RIGHT, TURN_NONE, TURN_LEFT, TURN_HAZARD = range(4)

STANDSTILL = 0.1  # m/s
SHIFT_BRAKE = 0.1  # the least brake that lets the shifter move

#: Report flags of faults and overrides, which are not simulated.
GLOBAL_CLEAR = dict.fromkeys(
    ("PACMOD_SYSTEM_OVERRIDE_ACTIVE", "STR_CAN_TIMEOUT", "BRK_CAN_TIMEOUT", "PACMOD_SUBSYSTEM_TIMEOUT",
     "VEH_CAN_TIMEOUT", "PACMOD_SYSTEM_FAULT_ACTIVE", "CONFIG_FAULT_ACTIVE", "USR_CAN_READ_ERRORS"), 0)
SYSTEM_CLEAR = dict.fromkeys(
    ("OVERRIDE_ACTIVE", "COMMAND_OUTPUT_FAULT", "INPUT_OUTPUT_FAULT", "OUTPUT_REPORTED_FAULT", "PACMOD_FAULT",
     "VEHICLE_FAULT"), 0)

SYSTEMS = ("ACCEL", "BRAKE", "STEERING", "SHIFT", "TURN")


@dataclass
class SteeringGear:
    """The steering wheel to tire ratio, ``a + b v^2 - c |wheel|``.

    pacmod_interface converts tire angles with this formula and the vgr_coef_*
    parameters; the simulated car has the same gear.
    """

    a: float = 15.713
    b: float = 0.053
    c: float = 0.042

    def tire(self, wheel: float, speed: float) -> float:
        return wheel / max(1e-5, self.a + self.b * speed * speed - self.c * abs(wheel))

    def wheel(self, tire: float, speed: float) -> float:
        return tire * (self.a + self.b * speed * speed) / (1.0 + self.c * abs(tire))


@dataclass
class Command:
    enable: bool = False
    value: float = 0.0
    rate: float = 0.0
    at: float = -math.inf


@dataclass
class PacmodEcu:
    """The unit's logic, without CAN or clock: times are passed in."""

    #: The tire angle at CARLA's full steer (Lincoln MKZ), the wheels' max_steer_angle.
    #: Not vehicle_info's max_steer_angle, Autoware's own limit, which this node is also given.
    full_steer_angle: float = math.radians(70.0)
    wheel_radius: float = 0.383
    wheel_tread: float = 1.64
    command_timeout: float = 0.2
    manual_brake: float = 0.5
    gear: SteeringGear = field(default_factory=SteeringGear)

    def __post_init__(self):
        self.commands = {system: Command() for system in SYSTEMS}
        self.ignition = False
        self.speed = 0.0
        self.tire = 0.0  # left-positive
        self.yaw_rate = 0.0
        self.shift = SHIFT_PARK
        self.turn = TURN_NONE
        self.wheel_target = 0.0
        self.throttle = 0.0
        self.brake = self.manual_brake
        self.stepped = None

    # ------------------------------------------------------------- inputs
    def on_vehicle_state(self, fields):
        self.speed = float(fields["Speed"])
        self.tire = -float(fields["Steer"]) * self.full_steer_angle
        self.yaw_rate = float(fields["YawRate"])

    def on_ignition(self, on: bool):
        """Every ignition cycle starts as a car does: disabled and in park."""
        if on != self.ignition:
            self.__post_init__()
            self.ignition = on

    def on_command(self, name, fields, now: float) -> bool:
        """Take a frame if it is a command; ``name`` is None for one of another DBC (the bus is shared)."""
        system = name[: -len("_CMD")] if name and name.endswith("_CMD") else ""
        if system not in self.commands:
            return False
        value = fields["POSITION"] if system == "STEERING" else fields["COMMAND"]
        self.commands[system] = Command(
            bool(fields["ENABLE"]), float(value), float(fields.get("ROTATION_RATE", 0.0)), now)
        return True

    # -------------------------------------------------------------- state
    def timed_out(self, system: str, now: float) -> bool:
        command = self.commands[system]
        return command.enable and now - command.at > self.command_timeout

    def enabled(self, system: str, now: float) -> bool:
        return self.ignition and self.commands[system].enable and not self.timed_out(system, now)

    @property
    def wheel(self) -> float:
        return self.gear.wheel(self.tire, self.speed)

    def step(self, now: float) -> dict:
        """Advance to ``now`` and return the ``ActuatorCmd`` fields."""
        dt = 0.0 if self.stepped is None else max(0.0, now - self.stepped)
        self.stepped = now

        pedals = self.enabled("ACCEL", now) and self.enabled("BRAKE", now)
        self.throttle = _clamp(self.commands["ACCEL"].value, 0.0, 1.0) if pedals else 0.0
        self.brake = _clamp(self.commands["BRAKE"].value, 0.0, 1.0) if pedals else self.manual_brake

        if self.enabled("SHIFT", now) and abs(self.speed) < STANDSTILL and self.brake >= SHIFT_BRAKE:
            wanted = int(self.commands["SHIFT"].value)
            if wanted in (SHIFT_PARK, SHIFT_REVERSE, SHIFT_NEUTRAL, SHIFT_FORWARD, SHIFT_LOW):
                self.shift = wanted
        if self.enabled("TURN", now):
            self.turn = int(self.commands["TURN"].value)

        if self.enabled("STEERING", now):
            command = self.commands["STEERING"]
            reach = command.rate * dt
            self.wheel_target += _clamp(command.value - self.wheel_target, -reach, reach)
        else:
            self.wheel_target = self.wheel

        throttle, brake = self.throttle, self.brake
        if self.shift == SHIFT_PARK:
            throttle, brake = 0.0, 1.0
        elif self.shift == SHIFT_NEUTRAL:
            throttle = 0.0
        steer = -self.gear.tire(self.wheel_target, self.speed) / self.full_steer_angle
        return {
            "Throttle": throttle,
            "Brake": brake,
            "Steer": _clamp(steer, -1.0, 1.0),
            "Reverse": int(self.shift == SHIFT_REVERSE),
        }

    def reports(self, now: float) -> list:
        """PACMod's report frames as ``(name, fields)``."""
        enabled = {system: self.enabled(system, now) for system in SYSTEMS}
        output = {
            "ACCEL": self.throttle, "BRAKE": self.brake, "STEERING": self.wheel,
            "SHIFT": self.shift, "TURN": self.turn,
        }
        manual = {
            "ACCEL": 0.0, "BRAKE": 0.0 if enabled["BRAKE"] else self.manual_brake,
            "STEERING": 0.0, "SHIFT": self.shift, "TURN": TURN_NONE,
        }
        frames = [("GLOBAL_RPT", {
            **GLOBAL_CLEAR,
            "PACMOD_SYSTEM_ENABLED": int(all(enabled[s] for s in ("ACCEL", "BRAKE", "STEERING"))),
            "USR_CAN_TIMEOUT": int(any(self.timed_out(s, now) for s in SYSTEMS)),
        })]
        for system in SYSTEMS:
            command = self.commands[system].value
            if system == "TURN" and self.commands[system].at == -math.inf:
                command = TURN_NONE
            frames.append((f"{system}_RPT", {
                **SYSTEM_CLEAR,
                "ENABLED": int(enabled[system]),
                "COMMAND_TIMEOUT": int(self.timed_out(system, now)),
                "MANUAL_INPUT": manual[system],
                "COMMANDED_VALUE": command,
                "OUTPUT_VALUE": output[system],
            }))
        # The sensors give a magnitude; the shifter tells the direction.
        side = self.yaw_rate * self.wheel_tread / 2.0
        left, right = (abs(self.speed - side) / self.wheel_radius, abs(self.speed + side) / self.wheel_radius)
        frames.append(("WHEEL_SPEED_RPT", {
            "FRONT_LEFT": left, "FRONT_RIGHT": right, "REAR_LEFT": left, "REAR_RIGHT": right}))
        return frames


def _clamp(value: float, low: float, high: float) -> float:
    return min(max(value, low), high)


def run(ecu: PacmodEcu, car, pacmod, running, rate: float = 50.0, ignition_timeout: float = 2.0, log=print):
    """Serve the two channels until ``running()`` is false."""
    period = 1.0 / rate
    due = time.monotonic()
    ignition_seen = -math.inf
    while running():
        now = time.monotonic()
        if now >= due:
            if ecu.ignition and now - ignition_seen > ignition_timeout:
                log("The car is gone: ignition off")
                ecu.on_ignition(False)
            actuators = ecu.step(now)
            if ecu.ignition:
                car.send("ActuatorCmd", actuators)
                for name, fields in ecu.reports(now):
                    pacmod.send(name, fields)
            due = max(due + period, now)
        # Drain both: the bus carries far more frames than this loop turns.
        for channel in (car, pacmod):
            while (message := channel.recv(timeout=0.0)) is not None:
                if message.name == "VehicleState":
                    ecu.on_vehicle_state(message.fields)
                elif message.name == "PowerMode":
                    if message.fields["Ignition"]:
                        ignition_seen = time.monotonic()
                    ecu.on_ignition(bool(message.fields["Ignition"]))
                else:
                    ecu.on_command(message.name, message.fields, time.monotonic())
        time.sleep(min(0.002, max(0.0, due - time.monotonic())))


def main(args=None):
    import hilspy
    import rclpy
    from rclpy.executors import ExternalShutdownException

    from .hils_vehicle_interface import package_file

    rclpy.init(args=args)
    node = rclpy.create_node("hils_pacmod_ecu")

    def p(name, default):
        return node.declare_parameter(name, default).value

    url = p("can_url", "can://vcan0")
    defaults = PacmodEcu()
    ecu = PacmodEcu(
        full_steer_angle=p("full_steer_angle", defaults.full_steer_angle),
        wheel_radius=p("wheel_radius", defaults.wheel_radius),
        wheel_tread=p("wheel_tread", defaults.wheel_tread),
        command_timeout=p("command_timeout_s", defaults.command_timeout),
        manual_brake=p("manual_brake", defaults.manual_brake),
        gear=SteeringGear(p("vgr_coef_a", 15.713), p("vgr_coef_b", 0.053), p("vgr_coef_c", 0.042)),
    )
    car = hilspy.open(url, f"dbc:{package_file('config', 'hils', 'hils_vehicle.dbc')}")
    pacmod = hilspy.open(url, f"dbc:{package_file('config', 'hils', 'pacmod.dbc')}")
    node.get_logger().info(f"Simulated PACMod on {url}")
    try:
        run(ecu, car, pacmod, rclpy.ok, p("rate_hz", 50.0), p("ignition_timeout_s", 2.0), node.get_logger().warning)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        car.close()
        pacmod.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
