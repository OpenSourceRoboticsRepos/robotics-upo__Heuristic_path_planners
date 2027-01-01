# CLAUDE.md

Heuristic path planners in 2D and 3D (A*, Theta*, Lazy Theta* and cost-aware variants M1 and M2), C++17, ROS Noetic,
MIT. Code of Cobano et al., IROS 2022 (Lazy Theta* M1 is the planner of the paper).

## Build and run

- `catkin_make` in a Noetic workspace; `-DBUILD_ROS_SUPPORT=OFF` builds only the planner libraries.
- `roslaunch heuristic_planners planner.launch algorithm_name:=costlazythetastar` (opens RViz), then
  `rosservice call /planner_ros_node/request_path` with start and goal in metres.
- The first launch of a map computes a distance grid (1 to 2 min) and saves it as `<map>.gridm` beside the map.

## Architecture

- `include/Planners`, `src/Planners`: one class per planner, all under `AlgorithmBase`. `computeG`, `ComputeCost`
  and `SetVertex` hold the differences.
- `include/utils/world.hpp`: the voxel grid. `src/utils/LineOfSight.cpp`: Bresenham checks and the length limit.
- `include/Grid3D/grid3d.hpp`: OctoMap to distance grid and cost.
- `src/ROS/planner_ros_node.cpp`: node, services, metrics. `resources/3dmaps`: maps.
- Node names: `costastar` = AStarM1, `costhetastar` = ThetaStarM1, `costlazythetastar` = LazyThetaStarM1,
  `*safetycost` = M2.
- Branch `edf_properties` holds the settings of the later preprint (weight 500, line of sight 1 m, cost 1/EDF).

## Docker (replication)

- `docker/Dockerfile.demo`: package unchanged, plain libraries, branch `edf_properties`, driver, grids of two maps.
- `docker/demo/run_demo.py`: checks and tables; `--full --out <dir>` for all planners and scenarios.
- `docker/demo/driver.cpp`: calls the planner classes as the node does. `btmap.py`: own map reader and path checks.
- `docker/demo/node_run.py`: shipped launch file without RViz, and the README service call.
