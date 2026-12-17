# Terrain navigation planner in xd-uav-system

This directory contains the ROS 1 terrain planner integrated into the
`xd-uav-system` catkin workspace. Existing simulation launches also use the
Gazebo world/resources under `/home/dell/terrain-navigation`.

## Contents

- `planner_msgs`: planner status and route messages.
- `terrain_navigation`: terrain map, route, and path data structures.
- `terrain_planner`: OMPL/RRT* and Dubins fixed-wing planning core.
- `terrain_navigation_ros`: ROS planner node, MAVROS state inputs, topic-based
  planner commands, and global `nav_msgs/Path` output.
- `third_party`: source dependencies required by these packages (`grid_map`,
  `grid_map_geo`, `eigen_catkin`, and `catkin_simple`).
- `resources`: elevation/color rasters and Gazebo terrain files.
- `scripts/build_gazebo_terrain.py`: Gazebo terrain asset generator.

To change the ROS behavior and global path output, start with
`terrain_navigation_ros/src/terrain_planner.cpp` and
`terrain_navigation_ros/include/terrain_navigation_ros/terrain_planner.h`.
The search algorithm is under `terrain_planner/src/`; terrain sampling is
under `terrain_navigation/src/`.

## Gazebo terrain assets

`scripts/build_gazebo_terrain.py` generates a textured triangle mesh whose
visual and collision surfaces stop at the original DEM's rectangular pixel
edges. There is no square padding, copied border terrain, skirt, or outside
ground plane. The current Davos footprint is 5590 x 4950 m. The GPS launch
position and terrain height beneath it remain aligned to local zero.

```bash
/usr/bin/python3 scripts/build_gazebo_terrain.py
/usr/bin/python3 scripts/test_build_gazebo_terrain.py -v
```

The world uses `resources/gazebo_terrain/davosdorf_terrain.dae` for both display
and collision, with the original rectangular `davosdorf_orthophoto.png` as its
texture. `davosdorf_heightmap.png` is a 16-bit inspection image; mesh elevations
come directly from the DEM without PNG height quantization. `--image-size`
controls mesh grid density; its default preserves the current DEM resolution.
The visual inherits the mesh's satellite texture material. Adding a color-only
SDF material to this visual overrides that texture in Gazebo Classic.

When a launch uses `/home/dell/terrain-navigation/resources/davosdorf_terrain.world`,
regenerate assets with that checkout's copy of the script as well. Each generated
world references assets in its own output directory. Relaunch Gazebo to load
changed terrain assets.

## Build

Use your source-built MAVROS overlay, then build from the main workspace:

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
cd ~/xd-uav-system
catkin_make --pkg planner_msgs terrain_navigation terrain_planner terrain_navigation_ros grid_map_core grid_map_msgs grid_map_cv grid_map_ros grid_map_pcl grid_map_geo -j2
source devel/setup.bash
```

Other ROS packages and system libraries declared in the package manifests
must be available, including OMPL, GDAL, GeographicLib, and PCL. MAVROS comes
from the existing source-built workspace overlay.

The DEM coverage regression tests can be built and run from the workspace after
sourcing its `devel/setup.bash`:

```bash
cmake --build build --target terrain_planner-test -j2
./devel/lib/terrain_planner/terrain_planner-test
rostest terrain_navigation_ros controller_constraints.test
```

## Planner-only launch

The planner launch starts one instance under the requested UAV namespace. It
relies on the shared world TF manager and that UAV's single-TF manager; it does
not start PX4, Gazebo, MAVROS, or create a competing world-to-map transform.

The planner keeps projected terrain calculations in a per-UAV
uavX/terrain_map frame, registers that frame in the existing world TF tree, and
converts the global route to the shared world frame. The controller can
transform the same path through world -> uavX/local_origin -> uavX/odom.

Start one planner per aircraft, with each output remapped to that aircraft's
controller path input:

    roslaunch terrain_navigation_ros planner_only.launch uav_name:=uav1 location:=davosdorf path_output_topic:=/uav1/control/reference/path
    roslaunch terrain_navigation_ros planner_only.launch uav_name:=uav2 location:=davosdorf path_output_topic:=/uav2/control/reference/path

Before launching, start the shared xd_uav_world_tf_manager and each aircraft's
MAVROS and xd_uav_single_tf_manager stack. Verify the TF chain with:

    rosrun tf tf_echo world uav1/odom

## Planner inputs

The planner accepts standard ROS topics under each UAV namespace. For example,
the goal is a `geometry_msgs/PointStamped` and its `header.frame_id` defines the
coordinate frame. The goal position is converted into the planner's DEM frame.
If `frame_id` is empty, the planner uses `planning_input_frame` (default:
`world`). Point coordinates are in meters; replace the example with the desired
world-frame goal.

```bash
rostopic pub --once /uav1/terrain_planner/goal geometry_msgs/PointStamped \
  '{header: {frame_id: world}, point: {x: 100.0, y: 100.0, z: 100.0}}'
rostopic pub --once /uav1/terrain_planner/plan std_msgs/Empty '{}'
```

`plan` uses the latest valid state from
`/uav1/state_estimator/main/odom` as the start. The estimator pose in
`uav1/odom` is transformed through TF into `uav1/local_origin`, reversed
through the `gp_origin` local Cartesian reference into WGS84, projected to
LV03, then offset by the DEM map origin. `/uav1/state_estimator/state_valid`
must be true.
There is no start-position input. The horizontal start remains the aircraft's
position; the planner checks its altitude against the safe terrain corridor.
The estimator topics, pose freshness timeout, geodetic-origin topic, turn
radius, terrain clearance, map altitude margin, startup-climb limits, planning
budget, and altitude-check setting are configured in
`terrain_navigation_ros/config/planner.yaml`. For
example, change
`estimator_pose_timeout: 5.0` to `estimator_pose_timeout: 3.0` to allow the
latest estimator message to be up to three seconds old. The current configured
value is five seconds. A different YAML file
can be selected with the launch argument `planner_config:=/path/to/planner.yaml`.

The goal's z value is ignored. At the goal, the planner chooses an altitude
above the DEM-derived minimum-clearance surface (`minimum_terrain_clearance`,
50 m by default). Outside the DEM, it uses the assumed ground height described
below. The global altitude ceiling is the highest valid elevation in the loaded
DEM (or the assumed outside ground, if higher and outside flight is enabled)
plus `map_altitude_margin` (120 m by default).

### DEM coverage and mission search area

`allow_outside_dem: true` in `planner.yaml` allows the aircraft, route, startup
climb, and terminal orbit to extend beyond the loaded DEM. Each planning request
rebuilds its horizontal search bounds around the DEM, current aircraft position,
startup climb, and complete goal orbit, then adds `planning_bounds_margin`
(300 m by default, automatically at least twice the controller loiter radius). The
existing DEM and geographic coordinate conversions are still used; runtime DEM
replacement and arbitrary map projections are not implemented by this change.

Inside DEM coverage, terrain checks continue to use its actual elevation and
clearance layers. Invalid cells inside coverage remain invalid. Outside coverage,
the planner assumes flat ground at `outside_dem_elevation`, expressed in the
**same vertical datum as DEM elevations**, not world/odom-relative z. If this
optional parameter is omitted, the lowest finite DEM elevation is used. The
normal route keeps `minimum_terrain_clearance` above that assumed ground; the
startup climb uses `startup_climb_minimum_clearance` while gaining altitude.
This assumption does not verify actual terrain outside the supplied DEM. For
real terrain, supply elevation coverage along the approach corridor as well.

For example, to use a known outside ground height, add the following to your
planner YAML (replace 1500 with the correct DEM-datum height):

```yaml
allow_outside_dem: true
outside_dem_elevation: 1500.0
planning_bounds_margin: 300.0
```

Set `allow_outside_dem: false` to restore rejection at the DEM boundary. Restart
the planner after changing these settings. Altitude search bounds still apply,
including when `check_max_altitude` is false; increase `map_altitude_margin` if
the required flight altitude exceeds the configured search ceiling.

The radius for all route turns, the startup climb, and the terminal orbit is read from the controller's
`/uav1/controller/fixedwing/modes/loiter/radius` and
the goal orbit direction from `/uav1/controller/fixedwing/modes/loiter/direction`
(with the UAV namespace substituted). The planner has no independent
`minimum_turn_radius` parameter. It waits for a valid controller radius before
loading terrain or accepting requests. Radius changes apply to the next planning
request and rebuild the radius-dependent minimum-safe-altitude layer; they do not
alter an RRT problem halfway through its search.
After a rebuild the pending request resumes automatically from the next valid
estimator pose, so terrain processing does not leave it using a stale start.
The goal's terrain-clearance altitude is computed along the
whole orbit, using actual DEM data inside coverage and the outside assumption
where enabled.

The route starts at the estimator's current position and velocity. If the
aircraft is below the safe altitude needed to enter the route, the planner
first creates a gradual fixed-wing climbing turn and validates it against the
DEM and configured outside assumption. The transition uses `cruise_speed`, `maximum_climb_rate`, and
`maximum_climb_angle`. `startup_climb_minimum_clearance` (10 m by default)
checks the transition against the terrain directly below it; the main route
still uses the configured 50 m terrain-clearance surface. If the aircraft is
already below this startup clearance, the planner rejects the request rather
than claiming a safe climb.
`maximum_climb_angle` is in radians and also sets the main Dubins route's maximum
climb/descent angle (0.25 rad in the default YAML). The startup climb additionally
limits vertical speed to `maximum_climb_rate`.

After a route is available, publish `std_msgs/Empty` to
`/uav1/terrain_planner/execute_path` to activate the planner's internal route
following state. The planned route is also published as a latched
`nav_msgs/Path` with `header.frame_id` set to `world`, using the configured
`path_output_topic` so the controller connection remains unchanged.

Other inputs are:

- `/uav1/terrain_planner/planner_state` (`std_msgs/UInt8`): `1` hold, `2`
  navigate, `3` rollout, `4` abort, `5` return.
- `/uav1/terrain_planner/check_max_altitude` (`std_msgs/Bool`): toggle maximum
  altitude collision checks. Its initial value comes from the
  `check_max_altitude` setting in `planner.yaml`.

Select the terrain dataset with the launch-time `location` argument. It is
map configuration, not a runtime planner command.
