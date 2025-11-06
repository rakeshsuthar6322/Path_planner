import math
import numpy as np
import pytest

from path_planner.path_planner_test import (
    interpolate_path_points,
    smooth_path,
    HybridAStarNode,
)

def test_interpolate_path_points():
    path = [(0, 0), (2, 0)]
    interpolated = interpolate_path_points(path, 0.5)
    assert len(interpolated) > 2
    assert interpolated[0] == (0.0, 0.0)
    assert interpolated[-1] == (2.0, 0.0)

def test_interpolate_edge_cases():
    assert interpolate_path_points([(0, 0)]) == [(0, 0)]
    result = interpolate_path_points([(0, 0), (0, 0)], 0.5)
    assert result[0] == (0.0, 0.0)
    assert result[-1] == (0, 0)
    assert len(result) >= 1

def test_smooth_path_heading_constraint():
    path = [(0, 0, 0.0), (1, 0, 0.0), (2, 1, math.radians(45))]
    smoothed = smooth_path(path, math.radians(30))
    
    for i in range(1, len(smoothed)):
        yaw1 = smoothed[i - 1][2]
        yaw2 = smoothed[i][2]
        if not (math.isnan(yaw1) or math.isnan(yaw2)):
            delta_yaw = abs(yaw2 - yaw1)
            assert delta_yaw <= math.radians(30)

def test_smooth_path_identity():
    path = [(0, 0, 0.0), (1, 0, 0.0), (2, 0, 0.0)]
    smoothed = smooth_path(path, math.radians(10))
    assert smoothed == path

def test_plan_simple_path():
    h, w = 30, 30
    map_data = np.zeros((h, w), dtype=np.int16)
    costmap = np.zeros_like(map_data, dtype=float)

    planner = HybridAStarNode(
        grid=map_data,
        costmap=costmap,
        start=(5, 5),
        goal=(7, 7),               # closer goal for higher success chance
        start_yaw=0.0,
        goal_yaw=math.radians(45),
        wheelbase=1.0,             # smaller wheelbase = easier turns
        max_steer_deg=60.0,        # larger steering angle
        map_resolution=0.1,
        map_origin=(0.0, 0.0),
    )

    path = planner.plan()
    assert path is not None
    assert isinstance(path, list)
    assert all(len(p) == 3 for p in path)

def test_hybrid_astarnode_straight_line():
    grid = np.zeros((20, 20), dtype=np.int16)
    costmap = np.zeros_like(grid, dtype=float)

    planner = HybridAStarNode(
        grid=grid,
        costmap=costmap,
        start=(5, 5),
        goal=(15, 5),
        start_yaw=0.0,
        goal_yaw=0.0,
        wheelbase=1.0,
        max_steer_deg=30,
        map_resolution=0.1,
        map_origin=(0.0, 0.0),
    )

    path = planner.plan()
    assert path is not None
    assert len(path) > 2
    assert path[0][:2] != path[-1][:2]

def test_hybrid_astarnode_curved_path_hits_obstacle():
    h, w = 50, 50
    map_data = np.zeros((h, w), dtype=np.int16)
    map_data[24:28, 25:28] = 100  # Larger wall
    costmap = np.zeros_like(map_data, dtype=float)

    planner = HybridAStarNode(
        grid=map_data,
        costmap=costmap,
        start=(25, 25),
        goal=(27, 27),
        start_yaw=0.0,
        goal_yaw=math.radians(45),
        wheelbase=0.5,
        max_steer_deg=30.0,
        map_resolution=0.05,
        map_origin=(0.0, 0.0),
    )

    path = planner.plan()
    assert path is None

def test_node_key_discretization():
    planner = HybridAStarNode(
        grid=np.zeros((10, 10)),
        costmap=np.zeros((10, 10)),
        start=(0, 0),
        goal=(0, 0),
        start_yaw=0.0,
        goal_yaw=0.0,
        wheelbase=1.0,
        max_steer_deg=30,
        map_resolution=1.0,
        map_origin=(0.0, 0.0),
    )

    key1 = planner._node_key(0.05, 0.05, math.pi + 0.1)
    key2 = planner._node_key(0.05, 0.05, -math.pi + 0.1)
    assert isinstance(key1, tuple)
    assert key1 == key2  # yaw normalization

def test_node_key_spacing():
    planner = HybridAStarNode(
        grid=np.zeros((10, 10)),
        costmap=np.zeros((10, 10)),
        start=(0, 0),
        goal=(0, 0),
        start_yaw=0.0,
        goal_yaw=0.0,
        wheelbase=1.0,
        max_steer_deg=30,
        map_resolution=1.0,
        map_origin=(0.0, 0.0),
    )

    key1 = planner._node_key(0.9, 0.9, 0)
    key2 = planner._node_key(1.1, 1.1, 0)
    assert key1 != key2
