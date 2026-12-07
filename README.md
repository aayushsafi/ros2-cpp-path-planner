# A* Path Planner and Path Follower in C++ for ROS 2
[![CI](https://github.com/aayushsafi/ros2-cpp-path-planner/actions/workflows/ci.yml/badge.svg)](https://github.com/aayushsafi/ros2-cpp-path-planner/actions/workflows/ci.yml)

A mobile-robot navigation stack written from scratch in **C++17**: an A* grid planner with obstacle inflation, a pure-pursuit path follower, and a LiDAR safety stop, running as **ROS 2 Jazzy** nodes on a simulated robot in Gazebo Harmonic. The map comes from my earlier [SLAM project](https://github.com/aayushsafi/ros2-lidar-slam-nav2).

![A* path around an obstacle](docs/path_around_block.png)

*Planned path (red) from the top corridor around the block. Black: walls, light blue: 0.33 m safety zone (robot radius), grey: unknown, white: free.*

## Architecture

```
 RViz "2D Goal Pose"                   /scan (LiDAR)
        │ /goal_pose                         │
        ▼                                    ▼
 ┌──────────────┐  /planned_path   ┌────────────────┐  /cmd_vel   ┌──────────┐
 │ planner_node │ ───────────────▶ │ follower_node  │ ──────────▶ │  robot   │
 │ A* on /map   │  nav_msgs/Path   │ pure pursuit + │  Twist      │ (Gazebo) │
 └──────────────┘                  │ safety stop    │             └──────────┘
        ▲  /map (map_server)       └────────────────┘
        └── TF map → base_footprint (AMCL) ──┘
```

| Part | What it does |
|---|---|
| `core/` | Planner library without ROS: PGM/YAML map loading, inflation by the robot radius, 8-connected A* with a Euclidean heuristic, image export, unit tests |
| `planner_node` | Converts `nav_msgs/OccupancyGrid` into the core grid, gets the robot pose from TF, plans on every new goal, publishes `nav_msgs/Path` |
| `follower_node` | Pure pursuit with a 0.4 m lookahead at 20 Hz, turns on the spot for sharp corners, stops if the LiDAR sees anything closer than 0.5 m in the front 60° |

Only the map server and AMCL localization come from Nav2; planning, path following and the safety stop are my own code.

## Results

**Planner (command-line tool on the SLAM map, 157 × 117 cells at 5 cm):**

| Case | Path length | Cells expanded |
|---|---|---|
| Straight, open space (2 m) | 2.00 m | 40 |
| Diagonal to (1.0, −1.5) | 1.914 m (optimal on an 8-connected grid) | 268 |
| Around the block | 4.24 m (straight line 3.54 m) | 1198 |

Planning time inside the ROS node: about 1–1.5 ms per plan.

**In simulation:** the robot reached every goal (6 runs). With a box placed on the path that was not on the map, the follower stopped 0.47 m in front of it (0.5 m threshold plus about 3 cm reaction distance at 0.25 m/s and 20 Hz), waited, and finished the path once the box was removed.

**Unit tests (`core/test`)** check known answers on small hand-made maps: straight and diagonal path lengths, a path through a gap in a wall, no path through a closed wall, the inflation radius, and a goal next to the start.

## Lessons from debugging

- **Sim time vs. wall clock:** measuring planning time with `now()` gave 0.0 ms, because with `use_sim_time` it returns Gazebo's clock, which does not advance during a computation. Durations are now measured with `std::chrono::steady_clock`; ROS time is used only for message stamps.
- **QoS durability:** RViz received no path while its subscription was *Transient Local* and the publisher *Volatile*.
- **Map noise:** isolated unknown cells inside the room are blocked but not inflated; inflating each one by the robot radius would block most of the room.

## Build and run

Tested on Ubuntu 24.04 (WSL2), ROS 2 Jazzy, Gazebo Harmonic, g++ 13.

**Core library and tests (no ROS needed):**
```bash
cd core
cmake -S . -B build && cmake --build build
./build/test_astar
./build/plan 0.1 2.2 2.5 -0.4        # start x y, goal x y in metres; writes path.ppm
```

**ROS 2 nodes:** clone this repository into a workspace's `src` folder, then:
```bash
cd ~/planner_ws && colcon build && source install/setup.bash
# simulation + map server + AMCL from the SLAM project, then:
ros2 run cpp_planner_ros planner_node  --ros-args -p use_sim_time:=true
ros2 run cpp_planner_ros follower_node --ros-args -p use_sim_time:=true
```
Send a goal with **2D Goal Pose** in RViz (add a Path display on `/planned_path`), or:
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 2.0, y: 0.0}, orientation: {w: 1.0}}}"
```

## Limitations and next steps

- The planner uses the static map only; an obstacle that is not on the map makes the robot **stop**, not **replan**. Next step: add LiDAR obstacles to the grid and replan.
- Paths hug the safety zone; a cost gradient near walls (as in Nav2's inflation layer) would keep more clearance.
- Grid paths are not smoothed; the follower's lookahead smooths them while driving.
- Simulation only.

## Repository layout

```
core/                     planner library, command-line tool, unit tests (CMake)
ros2/cpp_planner_ros/     ROS 2 package: planner_node, follower_node
maps/                     SLAM map used in the tests (room_v2.pgm / .yaml)
docs/                     images
```

---
Built by Aayush Safi as a self-study project alongside an M.Sc. in Information Technology at TH OWL, Germany.

## Run with Docker

No ROS installation needed. The image builds the library, runs the unit tests and builds the ROS 2 package.

```bash
docker build -t ros2-cpp-path-planner .
mkdir -p out
docker run --rm -v "$PWD/out:/out" ros2-cpp-path-planner
```

This plans a path on the included map and writes `out/path.ppm`.
For a shell with ROS 2 Jazzy and the package sourced: `docker run -it --rm ros2-cpp-path-planner bash`
