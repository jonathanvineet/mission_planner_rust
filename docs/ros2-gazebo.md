# ROS 2 and Gazebo

Run the ArduPilot Iris runway simulation in Gazebo and connect Mission Planner RS over MAVLink. Gazebo provides the world and sensors. ArduPilot SITL provides autopilot telemetry and handles mission transfers. The upstream ROS launch also exposes Gazebo topics through `ros_gz_bridge` and ArduPilot topics through the micro-ROS agent.

## Prepare the simulation workspace

Use Ubuntu 22.04, ROS 2 Humble, and Gazebo Harmonic. Follow the system dependency steps in the [ArduPilot ROS 2 install guide](https://ardupilot.org/dev/docs/ros2-install.html) and [Gazebo setup guide](https://ardupilot.org/dev/docs/ros2-gazebo.html). Install MAVProxy and the Micro XRCE-DDS generator at `v4.7.0`. For `ros_gz_bridge` and `ros_gz_sim`, use the Debian packages `ros-humble-ros-gzharmonic-bridge` and `ros-humble-ros-gzharmonic-sim`. The default Humble bridge targets Gazebo Fortress. The manifest also builds `sdformat_urdf` against Harmonic so the robot state publisher can load the Iris model.

Use the [pinned source manifest](../integrations/ros2_gazebo/humble-harmonic.repos) when importing the overlay. Set `MP_REPOSITORY` to the absolute path of this Git checkout.

```sh
mkdir -p ~/ardu_ws/src
cd ~/ardu_ws
vcs import --recursive src < "$MP_REPOSITORY/integrations/ros2_gazebo/humble-harmonic.repos"
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
rosdep install --from-paths src --ignore-src -y --skip-keys 'ros_gz_bridge ros_gz_sim'
colcon build --base-paths src --packages-up-to ardupilot_gz_bringup \
  --allow-overriding sdformat_urdf --cmake-args -DBUILD_TESTING=OFF
```

## Launch and connect

Run these commands from the Mission Planner RS repository root. The example uses a simulation workspace at `~/ardu_ws`.

```sh
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
integrations/ros2_gazebo/launch-iris.sh --check
integrations/ros2_gazebo/launch-iris.sh
```

Add `--headless` to run the Gazebo server without its GUI and RViz. Each run creates a fresh working directory and prints its path. ROS launch logs are in its `log/` subdirectory. Press Ctrl+C in the launch terminal to stop the simulation.

In Mission Planner RS, open **Simulation** and select **Connect to Gazebo**. The app listens on loopback UDP port **14550**. Use the connection bar to disconnect when you are done. The Iris launch uses MAVProxy for the SITL TCP connection and forwards MAVLink to the Mission Planner UDP listener. Close any other application listening on that UDP port before connecting. This setup runs a single simulator on the same host as Mission Planner.

Check the simulation clock, Gazebo ground-truth odometry, and ArduPilot DDS time in another terminal with the same ROS setup. The Iris profile uses DDS domain 0 and vehicle namespace `/ap/v1`. Use standard ROS discovery so ROS nodes can discover the micro-ROS agent's DDS participant.

```sh
ros2 topic echo /clock --once
ros2 topic echo /odometry --once
ros2 topic echo /ap/v1/time --once
```

In Mission Planner, check that the vehicle heartbeat appears, the parameter table loads, and a test mission can be written and read back in the simulator.

## Run the end-to-end smoke test

With the ROS environment sourced and UDP port **14550** free, run the headless launcher and smoke test together. The runner prints the launch log path and shuts down the processes it started.

```sh
integrations/ros2_gazebo/smoke-iris.py
```

To run only the test, start a fresh session with `launch-iris.sh --headless`. Leave UDP port **14550** free for the test, and run the following command from the repository root in a terminal with the same ROS setup.

```sh
cargo test --locked -p missionplanner --test gazebo_iris -- --ignored --nocapture --exact gazebo_iris_smoke
```

The smoke test uses the desktop backend to discover ArduCopter, fetch parameters, and write and read back one waypoint. It also waits for ROS samples on `/clock`, `/odometry`, and `/ap/v1/time`. The test writes the simulator's mission, so use a fresh session.

## Start Gazebo from the desktop

On Linux, launch Mission Planner RS from the same sourced terminal used for the manual workflow. Open **Simulation**, choose **Headless** if desired, and select **Start Gazebo**. Mission Planner binds its loopback MAVLink listener before starting the Iris launch. **Stop Gazebo** stops the app-owned session and closes its connection. The Simulation tab displays the launch log path for troubleshooting. The external **Connect to Gazebo** action also works with a session started on the same machine outside the app.

## View ROS 2 telemetry

In **Simulation**, enter the odometry topic and select **Connect ROS 2**. For Iris, use `/odometry`. The desktop shows the clock, odometry reference and child frames, position, and heading. Values turn stale when no new sample arrives for two seconds. The bridge runs independently of the MAVLink connection, so it also works with an external ROS graph.

## View live ROS maps

1. Start a ROS mapping stack or map server that publishes a `nav_msgs/msg/OccupancyGrid` and a TF chain from the map header frame to the robot frame. For simulated SLAM, the upstream Iris maze and Cartographer workflow can produce a map. For the Iris runway profile, use a separate mapping node or map server. [ArduPilot Cartographer setup](https://ardupilot.org/dev/docs/ros2-cartographer-slam.html)
2. In **Simulation**, set **Map topic** (usually `/map`) and **Vehicle TF frame** (commonly `base_link`, or the robot's namespaced frame). Select **Connect ROS 2**. Use the same ROS domain and discovery configuration as the map publisher.
3. Select **Live ROS map**, also available in the **GNSS-Denied** tab. Gray-blue cells are unknown, light cells are free, and dark cells are occupied. The grid follows its ROS origin and rotation. The blue marker requires a fresh transform into the map frame. The last map remains visible when TF stops updating. Drag to pan, scroll to zoom, or choose **Fit map** to reset the view.

The live view displays ROS data independently of the desktop's local-frame mission planner. It accepts both active map updates and retained maps from a transient-local publisher. The viewer supports up to 4,194,304 cells with at most 4,096 cells on either axis.

Run the ROS map regression test from the repository root with Humble sourced.

```sh
cargo test --locked -p missionplanner --test ros_live_map -- --ignored --nocapture
```

## Connect to Typhon (PX4 and Fortress)

Start Typhon from its own ROS 2 Humble and Gazebo Fortress workspace. Source that workspace in the terminal that launches Mission Planner RS so it joins the same ROS domain. Use the **Simulation** settings below to connect to the external ROS graph. [Typhon runbook](https://github.com/RehaanJohn/Nidar_Simulation/blob/main/docs/RUNBOOK.md)

| Setting | Value |
| --- | --- |
| Odometry topic | `/odom` |
| Map topic | `/map` |
| Vehicle TF frame | `base_footprint` |

Select **Connect ROS 2**, then **Live ROS map**. Typhon's SLAM Toolbox supplies the grid and its transform to `odom`. The odometry bridge supplies the rest of the transform chain from PX4. For the separate MAVLink telemetry connection, use **UDP** port **14550** in the desktop connection bar. Give that port to Mission Planner for this session if QGroundControl normally listens there. [PX4 v1.14 simulation ports](https://docs.px4.io/v1.14/en/simulation/)

Use the Typhon/PX4 console for flight entry and Typhon's explorer for navigation. Mission Planner can monitor the 2D grid, vehicle pose, and PX4 telemetry. Typhon's 3D octree remains available in RViz.

With Typhon running and disarmed, use this check from the Mission Planner repository root in the sourced Typhon environment. If your isolated session uses a different MAVLink destination port, set `TYPHON_MAVLINK_PORT` to that port for the test.

```sh
cargo test --locked -p missionplanner --test typhon -- --ignored --nocapture
```
