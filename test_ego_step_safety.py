#!/usr/bin/env python3
"""
Unit tests for matlab_bridge input validation, ego_step's hard collision gate
and the obstacle previous-position tracking used by the continuous safety check.

    python test_ego_step_safety.py
"""

import math
import os
import sys

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import matlab_bridge as mb  # noqa: E402


def _expect_value_error(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError(f"{fn.__name__}{args} must raise ValueError")


def test_non_finite_inputs_rejected():
    mb.initialize_planner()
    _expect_value_error(mb.set_goal, float("nan"), 400)
    _expect_value_error(mb.plan_path, 300, float("inf"), 0.0)
    _expect_value_error(mb.safety_check, "abc", 1)
    _expect_value_error(mb.ego_step, 300, 400, float("nan"), 0.0)
    _expect_value_error(mb.ego_step, 300, 400, 10.0, 0.0, 0.016, float("inf"))


def test_ego_step_never_passes_through_obstacle_ahead():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    car_x = 600.0
    mb.update_obstacles([["car", car_x, 400, 0, 0]])
    x, y, v, h = 300.0, 400.0, 150.0, 0.0
    for _ in range(60):
        out = mb.ego_step(x, y, v, h, 1.0 / 30.0)
        x, y, v, h = out["x"], out["y"], out["v"], out["heading"]
        assert not out["collision"]
        assert x < car_x


def test_ego_step_free_road_moves_forward_without_collision():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    mb.update_obstacles([])
    mb.plan_path(300, 400, 0.0)
    out = mb.ego_step(300.0, 400.0, 50.0, 0.0, 1.0 / 60.0)
    assert out["safe_move"] is True and out["collision"] is False
    assert math.isinf(out["min_clearance"])
    assert out["x"] > 300.0


def test_collision_count_accumulates_in_metrics():
    mb.initialize_planner()
    mb.update_obstacles([["car", 300, 400, 0, 0]])   # EGO starts inside the car
    mb.ego_step(300.0, 400.0, 0.0, 0.0)
    m = mb.get_metrics()
    assert m["collision_count"] >= 1
    assert m["minimum_clearance"] < 0.0


def test_update_obstacles_tracks_previous_position():
    mb.initialize_planner()
    mb.update_obstacles([["car", 1000, 1000, 5, 0]])
    mb.update_obstacles([["car", 1005, 1000, 5, 0]])
    car = mb._SESSION.obstacles[0]
    assert (car.prev_x, car.prev_y) == (1000.0, 1000.0)
    assert (car.x, car.y) == (1005.0, 1000.0)


def test_update_obstacles_new_obstacle_has_no_motion_history():
    mb.initialize_planner()
    mb.update_obstacles([["car", 1000, 1000, 5, 0]])
    mb.update_obstacles([["truck", 2000, 2000, 0, 0]])
    t = mb._SESSION.obstacles[0]
    assert (t.prev_x, t.prev_y) == (t.x, t.y)


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"[PASS] {name}")
            except Exception as exc:  # noqa: BLE001
                failed += 1
                print(f"[FAIL] {name}: {type(exc).__name__}: {exc}")
    sys.exit(1 if failed else 0)
