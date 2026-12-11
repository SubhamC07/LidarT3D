# Nodding lidar point-cloud node

`scan_to_cloud` converts the 2D `/scan` LaserScan from the simulated or real
lidar into points in a fixed reference frame. It uses each beam's
`angle_min + index * angle_increment` and range, and looks up the
`base_frame <- laser` transform at that beam's acquisition time. The transform
accounts for the rocker angle while the lidar is scanning; the node does not
assume that the nod is stationary for an entire scan.

The scan callback waits until TF covers the last beam's measurement time, then
projects the entire scan. This avoids dropping scans when a sensor message
arrives slightly ahead of the latest joint transform.

The node publishes:

| Topic | Contents |
|---|---|
| `/points` | One transformed PointCloud2 for each LaserScan |
| `/points_accumulated` | Growing cloud, republished after every scan until the configured crank-turn count completes |

Both use `base_link` by default. `/points_accumulated` grows visibly in RViz as
each scan arrives, then holds the completed cloud after the configured number
of crank turns (one by default). At the simulation default of 0.03
revolutions/second, one turn takes about 33 seconds; set `frequency_hz` on the
simulation launch to change the motion speed and capture duration. `/points`
is published per scan. Accumulation needs valid `/joint_states` containing
`crank_joint` positions and TF data over the scan timestamps. To accumulate
more turns, edit the
`ACCUMULATION_REVOLUTIONS` constant near the top of
`lidar_scripts/scan_to_cloud.py`, then rebuild and source the workspace.

## Simulation

Build both packages and source the workspace:

```bash
cd ~/zoo
colcon build --packages-up-to nodding_lidar_description
source install/setup.bash
ros2 launch nodding_lidar_description simulation.launch.py
```

`simulation.launch.py` starts `scan_to_cloud` by default with simulated time,
bridges Gazebo's `/scan`, and publishes the compact linkage's calculated joint
states. The model's kinematic plugin synchronizes the crank, coupler, and
rocker positions; it does not simulate stepper torque, missed steps, or a
physical closed-loop linkage. View `/points` or `/points_accumulated` in RViz using
`base_link` as the fixed frame and a PointCloud2 display. The simulation RViz
configuration includes the growing accumulated-cloud display, while the single-scan
display is available but disabled by default. Disable automatic node startup with
`point_cloud:=false`; it can then be run separately:

```bash
ros2 run lidar_scripts scan_to_cloud
```

The simulated motor is currently represented by continuous crank phase at the
launch `frequency_hz` (default 0.03 turns/second), not by electrical step
pulses. Set launch `frequency_hz` to control speed; change
`ACCUMULATION_REVOLUTIONS` in the node source to control accumulated point
density. Its published joint positions drive both TF and Gazebo, so the cloud
uses the simulated rocker pose at each LaserScan beam time.

## Using an actual stepper motor

The compact mechanism directly couples the stepper shaft to `crank_joint`.
Have the motor controller or a `ros2_control` hardware interface publish
timestamped `/joint_states` for `crank_joint`, `pinion_joint`, and
`rod_visual_joint`, and publish the matching transforms through
`robot_state_publisher`. This point-cloud node consumes those TF transforms;
it must receive the **actual crank position**, not just the requested velocity
or a nominal motor frequency. Keep the crank position unwrapped across
revolutions; the node detects each 2π turn from that continuous value and
combines the configured number of turns before publishing
`/points_accumulated` is republished after each scan with all points collected
so far, then retains the final cloud when the configured turn count is reached.

For a step counter, calculate crank displacement from the count relative to a
known home position:

```text
crank_joint [rad] = direction * 2π * (step_count - home_count)
                    / (motor_steps_per_revolution * microsteps * G)
```

Here `motor_steps_per_revolution` is commonly 200 for a 1.8° stepper,
`microsteps` is the driver's configured microstep factor, and `G` is motor
revolutions per crank revolution (1 for the direct-drive model). Apply the
actual driver direction and a calibrated home/zero offset so `crank_joint = 0`
matches the URDF neutral pose. Derive rocker and coupler positions from the
four-bar geometry, or preferably measure the rocker with an encoder; their
joint states must correspond to the same timestamp as the crank state.

Open-loop step counts are estimates: a stalled or skipped step makes the
estimated TF wrong and therefore smears or misplaces points. Home against a
switch/index at startup and after faults, use conservative acceleration and
speed, and add an encoder if pose accuracy matters. Do not calculate position
by integrating elapsed time or infer it from the nominal RPM. A stepper
controller should timestamp state updates in ROS time and publish updates
faster than the lidar scan and nod motion need; avoid publishing duplicate
joint states if `ros2_control` already owns them.

`/points_accumulated` is accumulated in `base_link`, appropriate while the base is
stationary. For a moving platform, configure `base_frame:=odom` or another
continuous fixed world frame with valid TF, so each beam is placed in the
same frame. The cloud uses geometric range returns only; self-returns from the
bracket/linkage and occluded directions are not automatically removed.

Useful parameters include `scan_topic`, `joint_state_topic`, `crank_joint`,
`base_frame`, `points_topic`, `accumulated_points_topic`, and
`transform_timeout_sec`.
