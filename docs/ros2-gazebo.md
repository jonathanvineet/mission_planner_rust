# ROS 2 and Gazebo

Run the ArduPilot Iris runway simulation in Gazebo and connect Mission Planner RS over MAVLink. Gazebo provides the world and sensors. ArduPilot SITL provides autopilot telemetry and handles mission transfers. The upstream ROS launch also exposes Gazebo topics through `ros_gz_bridge` and ArduPilot topics through the micro-ROS agent.

## Prepare the simulation workspace

Use Ubuntu 22.04, ROS 2 Humble, and Gazebo Harmonic. Follow the [ArduPilot ROS 2 SITL setup](https://ardupilot.org/dev/docs/ros2-sitl.html) and [Gazebo setup](https://ardupilot.org/dev/docs/ros2-gazebo.html) to build the `ardupilot_gz_bringup` workspace. The Humble/Harmonic pairing requires Harmonic-compatible `ros_gz` packages or a matching source build. Record the exact revisions after building the workspace with `vcs export --exact src > ardupilot-gz.lock.repos` from its root.

## Launch and connect

Run these commands from the Mission Planner RS repository root. The example uses a simulation workspace at `~/ardu_ws`.

```sh
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
integrations/ros2_gazebo/launch-iris.sh --check
integrations/ros2_gazebo/launch-iris.sh
```

Add `--headless` to run the Gazebo server without its GUI and RViz. Each run creates a fresh working directory and prints its path. ROS launch logs are in its `log/` subdirectory. Press Ctrl+C in the launch terminal to stop the simulation.

In Mission Planner RS, open **Simulation** and select **Connect to Gazebo**. The app listens on loopback UDP port **14550**. Use the connection bar to disconnect when you are done. The Iris launch uses MAVProxy for the SITL TCP connection and forwards MAVLink to the Mission Planner UDP listener. Close any other application listening on that UDP port before connecting. This setup runs a single simulator on the same host as Mission Planner.

Check the simulation clock and Gazebo ground-truth odometry in another terminal with the same ROS setup.

```sh
ros2 topic echo /clock --once
ros2 topic echo /odometry --once
```

In Mission Planner, check that the vehicle heartbeat appears, the parameter table loads, and a test mission can be written and read back in the simulator.

## Run the end-to-end smoke test

With the ROS environment sourced and UDP port **14550** free, run the headless launcher and smoke test together. The runner prints the launch log path and shuts down the processes it started.

```sh
integrations/ros2_gazebo/smoke-iris.py
```

To run only the test, start a fresh session with `launch-iris.sh --headless`. Leave UDP port **14550** free for the test, and run the following command from the repository root in a terminal with the same ROS setup.

```sh
cargo test --locked -p missionplanner --test gazebo_iris -- --ignored --nocapture
```

The smoke test uses the desktop backend to discover ArduCopter, fetch parameters, and write and read back one waypoint. It also waits for ROS samples on `/clock` and `/odometry`. The test writes the simulator's mission, so use a fresh session.
