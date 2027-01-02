#!/usr/bin/env python3
"""
Unit tests for the session lifecycle of matlab_bridge: goal handling, status,
metrics reset and the ego_step time-step clamp.

    python test_session_lifecycle.py
"""

import os
import sys

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import matlab_bridge as mb  # noqa: E402


def test_plan_path_requires_goal():
    mb.initialize_planner()
    try:
        mb.plan_path(300, 400, 0.0)
    except RuntimeError as exc:
        assert "set_goal" in str(exc)
    else:
        raise AssertionError("plan_path without a goal must raise RuntimeError")


def test_goal_not_leaked_across_initialize():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    assert mb.get_planner_status()["goal"] is not None
    mb.initialize_planner()
    assert mb.get_planner_status()["goal"] is None


def test_status_counts_plans_and_obstacles():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    mb.update_obstacles([["car", 2000, 2000, 0, 0]])
    mb.plan_path(300, 400, 0.0)
    st = mb.get_planner_status()
    assert st["plan_calls"] == 1 and st["num_obstacles"] == 1
    assert st["num_waypoints"] > 0


def test_reset_metrics_clears_counters():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    mb.plan_path(300, 400, 0.0)
    assert mb.get_metrics()["plan_calls"] == 1
    mb.reset_metrics()
    m = mb.get_metrics()
    assert m["plan_calls"] == 0 and m["number_of_replans"] == 0
    assert m["collision_count"] == 0 and m["minimum_clearance"] == -1.0


def test_ego_step_clamps_huge_dt():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    mb.update_obstacles([])
    mb.plan_path(300, 400, 0.0)
    big = mb.ego_step(300.0, 400.0, 10.0, 0.0, 100.0)
    ref = mb.ego_step(300.0, 400.0, 10.0, 0.0, 0.12)
    assert big == ref


def test_obstacle_type_codes_are_unique():
    codes = mb.obstacle_type_codes()
    assert len(set(codes.values())) == len(codes)
    codes["car"] = -1                      # returned dict is a copy
    assert mb.obstacle_type_codes()["car"] != -1



def test_pothole_density_is_validated():
    for bad in (-0.1, float("nan"), float("inf"), 5.0, "lots"):
        try:
            mb.initialize_planner("", bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"pothole_density={bad!r} must raise ValueError")


def test_pothole_density_generates_potholes_within_bounds():
    assert mb.initialize_planner("", 0.0)["potholes"] == 0
    n = mb.initialize_planner("", 0.0018)["potholes"]
    assert 0 < n < 5000
    mb.initialize_planner()


def test_get_path_shape_matches_status_after_planning():
    mb.initialize_planner()
    mb.set_goal(4700, 400)
    mb.plan_path(300, 400, 0.0)
    path = mb.get_path()
    status = mb.get_planner_status()
    assert len(path["path_x"]) == len(path["path_y"]) == path["num_waypoints"]
    assert len(path["static_path_x"]) == len(path["static_path_y"]) == status["static_waypoints"]
    assert path["num_waypoints"] == status["num_waypoints"]
    assert 0 <= path["path_idx"] <= max(path["num_waypoints"], 1)


def test_get_path_before_any_goal_is_empty():
    mb.initialize_planner()
    path = mb.get_path()
    assert path["num_waypoints"] == 0 and path["path_x"] == [] and path["static_path_x"] == []


def test_get_metrics_reports_finite_clearance_when_no_obstacles_seen():
    mb.initialize_planner()
    mb.reset_metrics()
    m = mb.get_metrics()
    assert m["minimum_clearance"] == -1.0 and m["minimum_clearance_m"] == -1.0
    assert m["collision_count"] == 0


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
