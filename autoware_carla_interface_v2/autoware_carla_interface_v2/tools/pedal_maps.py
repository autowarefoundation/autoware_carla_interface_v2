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

"""pedal_maps: measure a CARLA vehicle's pedal maps for raw_vehicle_cmd_converter.

  ros2 run autoware_carla_interface_v2 pedal_maps measure runs.jsonl     # needs a CARLA server
  ros2 run autoware_carla_interface_v2 pedal_maps table runs.jsonl DIR   # DIR/<prefix>_*_map.csv

``measure`` starts from the spawn point of the level (Town10HD_Opt by default) with the longest
level straight, or ``--spawn-point``, and in synchronous mode at 20 Hz records the speed of runs
at a fixed pedal: pull-aways at each throttle, coasting at low throttle from 3.5, 7 and 14 m/s,
and stops at each brake from 12 m/s. The maps follow the road's grade, which the level's map
does not show: on Town10HD_Opt two straights that OpenDRIVE has level, 0.3 deg apart in the
car's pitch, give maps up to 0.27 m/s^2 apart.
``table`` turns them into acceleration against speed:

- the acceleration is the speed difference over 0.4 s; each cell is the median of the samples
  within 0.7 m/s of the column's speed (at least four), and empty cells are interpolated along
  the speed, or take the nearest one at the ends;
- the speed columns are smoothed over the gear changes ([1, 2, 1] / 4);
- a row is at least 0.005 m/s^2 beyond the row of less pedal, so the converter's inverse is
  unique;
- from standstill the vehicle does not move below the throttle ``--pull-away`` (0.25 for the
  MKZ): a row just below it (0.24) is added, and the standing acceleration of the rows up to
  that one rises from the coasting row's to 0;
- the brake map's first row is the accel map's (coasting).

config/hils/mkz_accel_map.csv and mkz_brake_map.csv are this of CARLA 1.0's
vehicle.lincoln.mkz, from ``measure --spawn-point 130`` (the 162 m straight at (-45.0, 115.0)).
"""

import argparse
import json
import statistics
import sys

SPEEDS = [0, 1.39, 2.78, 4.17, 5.56, 6.94, 8.33, 9.72, 11.11, 12.5, 13.89]
ACCEL_ROWS = [0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5]
BRAKE_ROWS = [0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8]
PULL_AWAY_THROTTLES = [0.21, 0.22, 0.23, 0.24]
COAST_THROTTLES = [0, 0.05, 0.1, 0.15, 0.2, 0.25]
DT = 0.05
MIN_STEP = 0.005


def measure(out_path, blueprint="vehicle.lincoln.mkz", level="Town10HD_Opt",
            host="localhost", port=2000, spawn_point=None):
    from ..carla_client import as_vehicle
    from ..carla_client import carla

    client = carla.Client(host, port)
    client.set_timeout(60.0)
    world = client.get_world()
    if level not in world.get_map().name:
        world = client.load_world(level)
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)
    vehicle = None
    try:
        length, spawn = longest_straight(world.get_map(), spawn_point)
        print(f"straight of {length:.0f} m from ({spawn.location.x:.1f}, {spawn.location.y:.1f})",
              flush=True)
        vehicle = as_vehicle(
            world.spawn_actor(world.get_blueprint_library().find(blueprint), spawn)
        )
        for _ in range(40):
            world.tick()
        home = vehicle.get_transform()
        forward = home.get_forward_vector()

        def speed():
            v = vehicle.get_velocity()
            return v.x * forward.x + v.y * forward.y

        def travelled():
            return vehicle.get_location().distance(home.location)

        def reset():
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
            vehicle.set_transform(home)
            vehicle.set_target_velocity(carla.Vector3D())
            vehicle.set_target_angular_velocity(carla.Vector3D())
            for _ in range(30):
                world.tick()

        def run_up(target):
            vehicle.apply_control(carla.VehicleControl(throttle=0.6))
            while speed() < target and travelled() < length * 0.55:
                world.tick()

        def record(control, ticks, stop):
            vehicle.apply_control(control)
            trace = [speed()]
            for _ in range(ticks):
                world.tick()
                trace.append(speed())
                if stop(trace):
                    break
            return trace

        with open(out_path, "w") as out:

            def write(kind, pedal, trace):
                out.write(json.dumps({"k": kind, "u": pedal, "v": trace}) + "\n")
                print(f"{kind} {pedal}: {trace[0]:.2f} -> {trace[-1]:.2f} m/s "
                      f"in {len(trace) * DT:.1f} s", flush=True)

            for throttle in sorted(set(ACCEL_ROWS + PULL_AWAY_THROTTLES + [0.067])):
                reset()
                write("t", throttle, record(
                    carla.VehicleControl(throttle=throttle), 500,
                    lambda t: travelled() > length - 45 or t[-1] > 15))
            for start in [14, 7, 3.5]:
                for throttle in COAST_THROTTLES:
                    reset()
                    run_up(start)
                    write("c", throttle, record(
                        carla.VehicleControl(throttle=throttle), 400,
                        lambda t: travelled() > length - 25 or t[-1] < 0.02))
            for brake in BRAKE_ROWS:
                reset()
                run_up(12)
                write("b", brake, record(
                    carla.VehicleControl(brake=brake), 300,
                    lambda t: t[-1] < 0.02 or travelled() > length - 5))
    finally:
        if vehicle is not None:
            vehicle.destroy()
        world.apply_settings(original)


def straight_length(carla_map, location, limit=200, step=2.0):
    """Return how far the road from a location keeps its heading and height, up to limit [m].

    Every branch is followed, so the result does not depend on the order the client lists
    the branches of a junction in.
    """
    start = carla_map.get_waypoint(location)
    yaw, z = start.transform.rotation.yaw, start.transform.location.z

    def keeps(wp):
        return (abs((wp.transform.rotation.yaw - yaw + 180) % 360 - 180) < 1.5
                and abs(wp.transform.location.z - z) < 0.3)

    best, stack, seen = 0.0, [(start, 0.0)], {}
    while stack:
        wp, length = stack.pop()
        key = (wp.road_id, wp.lane_id, round(wp.s, 1))
        if seen.get(key, -1.0) >= length:  # reached before from at least as far back
            continue
        seen[key] = length
        best = max(best, length)
        if length + step <= limit:
            stack.extend((n, length + step) for n in wp.next(step) if keeps(n))
    return best


def longest_straight(carla_map, spawn_point=None, limit=200):
    """Return (length, spawn point): the given spawn point, or the first with the longest road."""
    spawns = carla_map.get_spawn_points()
    if spawn_point is not None:
        return straight_length(carla_map, spawns[spawn_point].location, limit), spawns[spawn_point]
    best = None
    for spawn in spawns:
        length = straight_length(carla_map, spawn.location, limit)
        if best is None or length > best[0]:
            best = (length, spawn)
    return best


def samples(runs):
    """Return {pedal: [(speed, acceleration)]} for the accel map ('a') and the brake map ('b')."""
    out = {"a": {}, "b": {}}
    for run in runs:
        trace = run["v"]
        table = "b" if run["k"] == "b" else "a"
        first = 4 if run["k"] == "t" else 6  # past the step of the pedal
        for i in range(first + 4, len(trace) - 5):
            if trace[i - 4] > 0.1 and trace[i + 4] > 0.1:
                accel = (trace[i + 4] - trace[i - 4]) / (8 * DT)
                out[table].setdefault(run["u"], []).append((trace[i], accel))
    out["b"].setdefault(0, []).extend(out["a"].get(0, []))  # coasting: the same row in both
    out["a"][0] = out["b"][0]
    return out


def _interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    for (x0, y0), (x1, y1) in zip(zip(xs, ys), zip(xs[1:], ys[1:])):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def table(points, rows, sign):
    """Return the map's rows (one per pedal value) of acceleration at SPEEDS."""
    m = []
    for pedal in rows:
        cells = []
        for v in SPEEDS:
            near = [a for s, a in points.get(pedal, []) if abs(s - max(v, 0.4)) < 0.7]
            cells.append(statistics.median(near) if len(near) >= 4 else None)
        known = [(v, c) for v, c in zip(SPEEDS, cells) if c is not None]
        if not known:
            raise ValueError(f"no runs at pedal {pedal}: record more runs")
        xs, ys = zip(*known)
        m.append([_interp(v, xs, ys) for v in SPEEDS])
    m = [[r[0]] + [(r[j - 1] + 2 * r[j] + r[j + 1]) / 4 for j in range(1, len(r) - 1)] + [r[-1]]
         for r in m]
    for i in range(1, len(m)):  # more pedal is never less, and at least MIN_STEP more
        m[i] = [sign * max(sign * c, sign * p) for c, p in zip(m[i], m[i - 1])]
        m[i] = [p + sign * MIN_STEP if sign * (c - p) < MIN_STEP else c
                for c, p in zip(m[i], m[i - 1])]
    return m


def pedal_maps(runs, pull_away=0.25):
    """Return (accel rows, accel map, brake rows, brake map) from recorded runs."""
    points = samples(runs)
    accel_rows = list(ACCEL_ROWS)
    accel = table(points["a"], accel_rows, 1)
    n = accel_rows.index(pull_away)
    standing = accel[0][0]
    accel_rows.insert(n, round(pull_away - 0.01, 6))
    accel.insert(n, [a * 0.2 + b * 0.8 for a, b in zip(accel[n - 1], accel[n])])
    for i in range(1, n + 1):  # standing: no motion below the pull-away throttle
        accel[i][0] = standing + (0 - standing) * i / n
    brake = table(points["b"], BRAKE_ROWS, -1)
    brake[0] = list(accel[0])
    for i in range(1, len(brake)):
        brake[i] = [min(c, p) for c, p in zip(brake[i], brake[i - 1])]
    for rows_map, sign in ((accel, 1), (brake, -1)):
        for prev, row in zip(rows_map, rows_map[1:]):
            if not all(sign * (b - a) > 0 for a, b in zip(prev, row)):
                raise ValueError("a pedal map is not monotonic: record more runs")
    return accel_rows, accel, list(BRAKE_ROWS), brake


def write_csv(path, rows, m):
    with open(path, "w") as f:
        f.write("default," + ",".join(f"{v:g}" for v in SPEEDS) + "\n")
        for pedal, row in zip(rows, m):
            f.write(f"{pedal:g}," + ",".join(f"{x:.3f}" for x in row) + "\n")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    m = sub.add_parser("measure", help="drive the vehicle on a CARLA server and record the runs")
    m.add_argument("runs", help="JSON lines file to write the runs to")
    m.add_argument("--blueprint", default="vehicle.lincoln.mkz")
    m.add_argument("--level", default="Town10HD_Opt")
    m.add_argument("--host", default="localhost")
    m.add_argument("--port", type=int, default=2000)
    m.add_argument("--spawn-point", type=int, default=None,
                   help="index of the level's spawn point to start from; default: the one with "
                        "the longest straight (the MKZ maps: 130 of Town10HD_Opt)")
    t = sub.add_parser("table", help="write the pedal maps from recorded runs")
    t.add_argument("runs", nargs="+", help="JSON lines files of runs")
    t.add_argument("out_dir")
    t.add_argument("--prefix", default="mkz", help="files <prefix>_accel_map.csv, ..._brake_map.csv")
    t.add_argument("--pull-away", type=float, default=0.25,
                   help="the least throttle that moves the vehicle from standstill")
    args = parser.parse_args(argv)
    if args.command == "measure":
        measure(args.runs, args.blueprint, args.level, args.host, args.port, args.spawn_point)
        return 0
    runs = [json.loads(line) for path in args.runs for line in open(path) if line.strip()]
    accel_rows, accel, brake_rows, brake = pedal_maps(runs, args.pull_away)
    write_csv(f"{args.out_dir}/{args.prefix}_accel_map.csv", accel_rows, accel)
    write_csv(f"{args.out_dir}/{args.prefix}_brake_map.csv", brake_rows, brake)
    return 0


if __name__ == "__main__":
    sys.exit(main())
