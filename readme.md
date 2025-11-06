# Path Planner

ROS2 path planner repository for Autonomous Pupil Transport System (Team Elite).

## Main Contributor
Rakesh Suthar ([rakeshsuthar6322](https://github.com/rakeshsuthar6322))

## Component Description

The Path Planner is a core component of an Autonomous Pupil Transport System. It is responsible for planning and executing a safe and efficient route for the autonomous school shuttle. It receives real-time vehicle motion data, student pickup locations, destinations, obstacle detection, and motion state, then computes an obstacle-free path. The Path planner publishes a sequence of waypoints to navigate the shuttle efficiently from the starting point to the destination.

## Table of Contents
- [Nodes](#nodes)
- [RQT Graph](#rqt-graph)
- [Usage](#usage)
- [User Stories](#user-stories)
- [Detailed Functionality](#detailed-functionality)
- [Installation](#installation)
- [Testing](#testing)
- [References](#references)
- [License](#license)

## Nodes

### Node: `path_planner_node`

#### Topics

| **Topic Name** | **Input/Output** | **Message Type** | **Description** |
|---------------------------|---------------------|------------------------------|-----------------|
| `/map` | **Input** (Subscribe) | `nav_msgs/OccupancyGrid` | Provides the static occupancy map of the environment, used for obstacle avoidance. |
| `/odom` | **Input** (Subscribe) | `nav_msgs/Odometry` | Provides the shuttle's real-time position and orientation within the map frame. |
| `/student_destination_enu` | **Input** (Subscribe) | `geometry_msgs/PoseStamped` | Receives destination goals, including student pickup points and the final school destination. |
| `/path_data` | **Output** (Publish) | `nav_msgs/Path` | Publishes the computed path as a sequence of waypoints from the current location to the next goal. |
| `/student_reached` | **Output** (Publish) | `geometry_msgs/PoseStamped` | Publishes that the ego vehicle reached student location. Requesting for new path data. |

## RQT Graph

<div align="center">
    <img src="path_planner/Images/rqt.png" height=500, width=800>
</div>

# 🚗 Hybrid A* Path Planner for Autonomous Shuttle


### User Story M4

**C1.2** As a path planner component, I need the path planning component to use the Hybrid A* algorithm to calculate smooth, safe, and feasible trajectories from a starting point to a series of pickup and drop-off locations on a grid-based map. This will allow the shuttle to move efficiently and reliably, without needing to frequently replan or make sudden path changes.

#### Acceptance M4 Criteria:
- **AC1**: The Path Planner must publish a smooth Hybrid A* path on `/path_data` from the Shuttle’s current pose to each goal, staying clear of obstacles and map edges.  
- **AC2**: The path must be continuous, feasible for a car-like Shuttle, and have waypoints spaced no more than 3 cm apart, with no sudden direction changes.  
- **AC3**: The Path Planner must skip completed goals and only replan when the Shuttle moves more than 0.5 meters or receives new map or goal data.  
- **AC4**: All planned paths must keep the Shuttle at least 14 cells away from map edges and as centered as possible in open corridors.  


---
🚀 Module M6 Optimization: Hybrid A* Path Planning</strong> – Click to expand</summary>

### 🔄 Logic Improvements from M5 (A*) → M6 (Hybrid A*)

| Improvement Area | M5 (A*) | M6 (Hybrid A*) |
|------------------|---------|----------------|
| **Vehicle Constraints** | Ignores turning radius (holonomic) | Respects car-like constraints (non-holonomic) |
| **Orientation (Yaw)** | Not considered | Tracks yaw at each step |
| **Path Smoothness** | Grid-based & jagged | Interpolated + smoothed for comfort |
| **Obstacle Handling** | Basic grid check | Inflated costmap + edge buffers |
| **Path Feasibility** | Discrete, unrealistic turns | Kinematically feasible, continuous |
| **Goal Management** | Always replans | Replans only when needed |
| **Map Edge Avoidance** | Minimal | Keeps at least 14 cells away |

---

### ⭐ Features of the Hybrid A* Path Planner

- ✅ **Non-Holonomic Motion Model**  
  Models realistic vehicle steering behavior using wheelbase and max steering angle.

- ✅ **Yaw-Aware Planning**  
  Maintains heading (orientation) during planning and aligns with goal orientation.

- ✅ **Obstacle & Edge Avoidance**  
  Uses inflated occupancy grid and a costmap to avoid tight corridors and unsafe areas.

- ✅ **Path Interpolation**  
  Ensures waypoint spacing ≤ 3 cm for fine-grained trajectory following.

- ✅ **Path Smoothing**  
  Reduces sudden direction changes and sharp turns for smoother vehicle motion.

- ✅ **Selective Replanning**  
  Triggers path updates only if:
  - Shuttle moves more than 0.5 meters.
  - New map or goal is received.
  - Current goal is marked completed.

---

### ✅ M6 Acceptance Criteria Fulfilled

- **AC1**: Publishes a smooth Hybrid A* path on `/path_data` from current pose to goal.
- **AC2**: Waypoints are continuous, ≤ 3 cm apart, and follow a realistic vehicle path.
- **AC3**: Replans only when shuttle moves >0.5m or new goal/map is received.
- **AC4**: Maintains at least 14-cell clearance from map edges and remains centered in corridors.

---

### 🧩 Conclusion

> The Hybrid A* algorithm introduced in **Module M6** brings significant advancements in autonomous path planning compared to the basic A* used in **M5**. It accounts for vehicle dynamics, generates smooth and feasible trajectories, and ensures safer navigation through tighter corridors. The system is now better equipped for real-world or high-fidelity simulation deployment.

## Testing Criteria

The testing criteria outline the specific tests that should be performed to ensure that the acceptance criteria for each user story are met.


## Installation

1. Clone the repository:
   ```bash
   git clone https://git.hs-coburg.de/The_ELITE/TheElite_Path_Planner.git
   ```

2. Build the package:
   ```bash
   colcon build --packages-select path_planner
   ```

3. Source the workspace:
   ```bash
   source install/setup.bash
   ```

## Usage

### Launching the Nodes

To launch the path planner node, run the following command:

```bash
ros2 run path_planner path_planner_node
```

## Testing

### Unit Tests

To run the unit tests for this package, use the following command:

```bash
colcon test --packages-select path_planner
```

### Code Coverage

To run tests and generate a code coverage report (assuming pytest-cov and lcov are installed):

1. Run tests with coverage enabled:
   ```bash
   colcon test --packages-select path_planner --event-handlers console_direct+ --pytest-args "--cov=path_planner --cov-report=lcov"
   ```
   This command will run your tests and output `lcov.info` file in `install/path_planner/share/path_planner/`.

2. Generate an HTML coverage report:
   ```bash
   genhtml -o coverage_html_report install/path_planner/share/path_planner/lcov.info
   ```
   This will create a `coverage_html_report` directory with an interactive HTML report you can open in a web browser (e.g., `coverage_html_report/index.html`).

## References

978-1-5090-4804-5/17/$31.00 ©2017 IEEE

## License

This project is licensed under the **Apache 2.0 License** - see the [LICENSE](LICENSE) file for details.
