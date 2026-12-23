#!/usr/bin/env python3
"""Measure the pedal maps of CARLA's vehicle.lincoln.mkz for raw_vehicle_cmd_converter.

  python3 mkz_pedal_maps.py measure runs.jsonl     # drives the MKZ on a CARLA server
  python3 mkz_pedal_maps.py table runs.jsonl DIR   # writes DIR/mkz_{accel,brake}_map.csv

`measure` needs the CARLA Python client and a CARLA server (localhost:2000). It finds the
longest level straight of Town10HD_Opt and, in synchronous mode at 20 Hz, records the speed of
runs at a fixed pedal: pull-aways at each throttle, coasting at low throttle from 3.5, 7 and
14 m/s, and stops at each brake from 12 m/s. `table` turns them into acceleration against speed:

- the acceleration is the speed difference over 0.4 s; each cell is the median of the samples
  within 0.7 m/s of the column's speed (at least four), and empty cells are interpolated along
  the speed, or take the nearest one at the ends;
- the speed columns are smoothed over the gear changes ([1, 2, 1] / 4);
- a row is at least 0.005 m/s^2 beyond the row of less pedal, so the converter's inverse is
  unique;
- from standstill the MKZ does not move below throttle 0.25: the rows below it get a standing
  acceleration that rises to 0 there, and a row 0.24 is added between them;
- the brake map's first row is the accel map's (coasting).
"""

import argparse
import json

import numpy as np

SPEEDS = [0, 1.39, 2.78, 4.17, 5.56, 6.94, 8.33, 9.72, 11.11, 12.5, 13.89]
ACCEL_ROWS = [0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5]
BRAKE_ROWS = [0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8]
DT = 0.05


def measure(out_path):
    import carla

    client = carla.Client("localhost", 2000)
    client.set_timeout(60)
    world = client.get_world()
    if "Town10HD_Opt" not in world.get_map().name:
        world = client.load_world("Town10HD_Opt")
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    world.apply_settings(settings)
    vehicle = None
    try:
        length, spawn = longest_straight(world.get_map())
        print("straight", length, "m", flush=True)
        vehicle = world.spawn_actor(
            world.get_blueprint_library().find("vehicle.lincoln.mkz"), spawn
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

        def run_up(target, limit):
            vehicle.apply_control(carla.VehicleControl(throttle=0.6))
            while speed() < target and travelled() < limit:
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
                print(kind, pedal, "%.2f -> %.2f m/s in %.1f s"
                      % (trace[0], trace[-1], len(trace) * DT), flush=True)

            for throttle in [0, 0.05, 0.067, 0.1, 0.15, 0.2, 0.21, 0.22, 0.23, 0.24, 0.25,
                             0.3, 0.35, 0.4, 0.5]:
                reset()
                stop = lambda t: travelled() > length - 45 or t[-1] > 15  # noqa: E731
                write("t", throttle, record(carla.VehicleControl(throttle=throttle), 500, stop))
            for start in [14, 7, 3.5]:
                for throttle in [0, 0.05, 0.1, 0.15, 0.2, 0.25]:
                    reset()
                    run_up(start, length * 0.55)
                    stop = lambda t: travelled() > length - 25 or t[-1] < 0.02  # noqa: E731
                    write("c", throttle, record(carla.VehicleControl(throttle=throttle), 400, stop))
            for brake in BRAKE_ROWS:
                reset()
                run_up(12, length * 0.55)
                stop = lambda t: t[-1] < 0.02 or travelled() > length - 5  # noqa: E731
                write("b", brake, record(carla.VehicleControl(brake=brake), 300, stop))
    finally:
        if vehicle:
            vehicle.destroy()
        world.apply_settings(original)


def longest_straight(carla_map):
    """Return the spawn point with the longest road ahead that keeps its heading and height."""
    best = None
    for spawn in carla_map.get_spawn_points():
        start = carla_map.get_waypoint(spawn.location)
        yaw, z = start.transform.rotation.yaw, start.transform.location.z
        length, wp = 0, start
        while length < 200:
            ahead = [
                n for n in wp.next(2.0)
                if abs((n.transform.rotation.yaw - yaw + 180) % 360 - 180) < 1.5
                and abs(n.transform.location.z - z) < 0.3
            ]
            if not ahead:
                break
            wp, length = ahead[0], length + 2
        if best is None or length > best[0]:
            best = (length, spawn)
    return best


def samples(paths):
    """Return (speed, acceleration) pairs per pedal value for the accel and brake maps."""
    out = {"a": {}, "b": {}}
    for path in paths:
        for line in open(path):
            run = json.loads(line)
            trace = np.array(run["v"])
            table = "b" if run["k"] == "b" else "a"
            first = 4 if run["k"] == "t" else 6  # past the step of the pedal
            for i in range(first + 4, len(trace) - 5):
                if trace[i - 4] > 0.1 and trace[i + 4] > 0.1:
                    accel = (trace[i + 4] - trace[i - 4]) / (8 * DT)
                    out[table].setdefault(run["u"], []).append((trace[i], accel))
    out["b"].setdefault(0, []).extend(out["a"][0])  # coasting: the same row in both
    out["a"][0] = out["b"][0]
    return out


def table(points, rows, sign):
    speeds = np.array(SPEEDS)
    m = np.full((len(rows), len(SPEEDS)), np.nan)
    for i, pedal in enumerate(rows):
        p = np.array(points.get(pedal, [(99, 0)]))
        for j, v in enumerate(SPEEDS):
            near = p[abs(p[:, 0] - max(v, 0.4)) < 0.7]
            if len(near) >= 4:
                m[i, j] = np.median(near[:, 1])
    for i in range(len(rows)):
        known = ~np.isnan(m[i])
        if known.any():
            m[i] = np.interp(speeds, speeds[known], m[i][known])
    m[:, 1:-1] = (m[:, :-2] + 2 * m[:, 1:-1] + m[:, 2:]) / 4
    m = sign * np.maximum.accumulate(sign * m, axis=0)
    for i in range(1, len(rows)):
        m[i] = np.where(sign * (m[i] - m[i - 1]) < 0.005, m[i - 1] + sign * 0.005, m[i])
    return m


def write_csv(path, rows, m):
    with open(path, "w") as f:
        f.write("default," + ",".join(f"{v:g}" for v in SPEEDS) + "\n")
        for pedal, row in zip(rows, m):
            f.write(f"{pedal:g}," + ",".join(f"{x:.3f}" for x in row) + "\n")


def make_tables(paths, out_dir):
    points = samples(paths)
    accel_rows = list(ACCEL_ROWS)
    accel = table(points["a"], accel_rows, 1)
    n = accel_rows.index(0.25)
    standing = accel[0, 0]
    accel_rows.insert(n, 0.24)
    accel = np.insert(accel, n, accel[n - 1] * 0.2 + accel[n] * 0.8, axis=0)
    accel[1:n + 1, 0] = np.linspace(standing, 0, n + 1)[1:]
    brake = table(points["b"], BRAKE_ROWS, -1)
    brake[0] = accel[0]
    brake = np.minimum.accumulate(brake, axis=0)
    assert (np.diff(accel, axis=0) > 0).all() and (np.diff(brake, axis=0) < 0).all()
    write_csv(f"{out_dir}/mkz_accel_map.csv", accel_rows, accel)
    write_csv(f"{out_dir}/mkz_brake_map.csv", BRAKE_ROWS, brake)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    m = sub.add_parser("measure", help="drive the MKZ on CARLA and record the runs")
    m.add_argument("runs")
    t = sub.add_parser("table", help="write the pedal maps from recorded runs")
    t.add_argument("runs", nargs="+")
    t.add_argument("out_dir")
    args = parser.parse_args()
    if args.command == "measure":
        measure(args.runs)
    else:
        make_tables(args.runs, args.out_dir)


if __name__ == "__main__":
    main()
