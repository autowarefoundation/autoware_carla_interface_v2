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

"""tools.pedal_maps: the pedal maps from recorded runs, without a CARLA server."""

import json
import os

import pytest

from autoware_carla_interface_v2.tools import pedal_maps as pm

DRAG = 0.04  # [1/s] a car whose acceleration is 4 * throttle - 5 * brake - DRAG * v


def _accel(throttle, brake, v):
    return 4.0 * throttle - 5.0 * brake - DRAG * v


def _run(kind, pedal, v0, ticks):
    trace = [v0]
    for _ in range(ticks):
        throttle, brake = (0.0, pedal) if kind == "b" else (pedal, 0.0)
        v = max(trace[-1] + _accel(throttle, brake, trace[-1]) * pm.DT, 0.0)
        if v == 0.0 and trace[-1] == 0.0:
            break
        trace.append(v)
    return {"k": kind, "u": pedal, "v": trace}


def _runs():
    runs = [_run("t", u, 0.0, 400) for u in pm.ACCEL_ROWS if u > 0]
    runs += [_run("c", u, v0, 300) for v0 in (3.5, 7.0, 14.0) for u in pm.COAST_THROTTLES]
    runs += [_run("b", u, 12.0, 300) for u in pm.BRAKE_ROWS]
    return runs


def test_maps_follow_the_car():
    accel_rows, accel, brake_rows, brake = pm.pedal_maps(_runs())
    assert accel_rows == [0, 0.05, 0.1, 0.15, 0.2, 0.24, 0.25, 0.3, 0.35, 0.4, 0.5]
    assert brake_rows == pm.BRAKE_ROWS
    assert all(len(row) == len(pm.SPEEDS) for row in accel + brake)
    # Where the car was measured, a cell is its acceleration (smoothing a line keeps it).
    j = pm.SPEEDS.index(5.56)
    assert accel[accel_rows.index(0.3)][j] == pytest.approx(_accel(0.3, 0, 5.56), abs=0.02)
    assert brake[brake_rows.index(0.2)][j] == pytest.approx(_accel(0, 0.2, 5.56), abs=0.02)


def test_maps_are_monotonic_and_share_the_coasting_row():
    accel_rows, accel, brake_rows, brake = pm.pedal_maps(_runs())
    for prev, row in zip(accel, accel[1:]):
        assert all(b - a >= pm.MIN_STEP - 1e-9 for a, b in zip(prev, row))
    for prev, row in zip(brake, brake[1:]):
        assert all(a - b > 0 for a, b in zip(prev, row))
    assert brake[0] == accel[0]


def test_standing_acceleration_rises_to_zero_at_the_pull_away_throttle():
    accel_rows, accel, _, _ = pm.pedal_maps(_runs(), pull_away=0.25)
    standing = [row[0] for row in accel]
    n = accel_rows.index(0.24)
    assert standing[n] == pytest.approx(0.0)
    assert standing[:n + 1] == sorted(standing[:n + 1])
    assert standing[n + 1] > 0.0  # 0.25 moves the car


def test_too_few_runs_are_refused():
    with pytest.raises(ValueError):
        pm.pedal_maps([_run("t", 0.3, 0.0, 400)])


def test_table_command_writes_the_csv_files(tmp_path):
    runs = tmp_path / "runs.jsonl"
    runs.write_text("".join(json.dumps(r) + "\n" for r in _runs()))
    assert pm.main(["table", str(runs), str(tmp_path), "--prefix", "car"]) == 0
    lines = (tmp_path / "car_accel_map.csv").read_text().splitlines()
    assert lines[0] == "default," + ",".join(f"{v:g}" for v in pm.SPEEDS)
    assert len(lines) == 12
    assert os.path.exists(tmp_path / "car_brake_map.csv")
