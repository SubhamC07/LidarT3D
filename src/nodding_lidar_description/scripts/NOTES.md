# Nodding lidar — build and integration notes

## Current compact design

The active Xacro is based on `compact_lidar/nodding_lidar.urdf`. Its linkage is a crank-rocker four-bar with `crank_joint`, `rod_visual_joint`, and `pinion_joint`; there is no rack joint. The compact STL assets are used for the mechanism, while `rplidar_a1.STL` remains the primary lidar visual at native scale. The older CAD and ROS generators still produce the previous rack-slider design; do not run them over these meshes or the active Xacro.

Run the dependency-free four-bar regression check with:

```bash
python nodding_lidar_kinematics_test.py
```

## Kinematics and dimensions

- Crank throw: 30.49551 mm; rocker radius: 36 mm; coupler pivot spacing: 92.01100 mm; ground pivot spacing: 90 mm. The neutral crank offset is 0.06046682 rad and the rocker limit is ±1.04719755 rad (±60°). The solver returns the crank position, rocker angle, and continuous coupler-joint angle; the latter winds by -2π over a complete positive crank turn and must not be wrapped per frame.
- Both bearings are on the negative-Y side. The rocker and lidar carrier move together. The A1 scan origin lies on the **extension** of the shaft axis, at +62 mm along Y at neutral; no shaft passes through the lidar. This architecture may shadow some scan directions. Measure occlusion after assembly and mask or crop self-returns.
- The SLAMTEC A1M8 kit drawing gives 96.74 × 70.28 × 55 mm for the outer dimensions, and 70 mm between the two mounting rows with transverse pitches 56 and 40 mm. Row x coordinates are +28 and -42 mm relative to the head axis. `scan_h = 30 mm` is **provisional**: measure the height of the scan plane from the actual mounting-pad plane and update it before printing the carrier. Also calibrate scan-zero yaw and check driver scan direction against +X/CCW about +Z. A different height belongs in CAD (physical carrier) as well as the sensor pose, not just an arbitrary TF adjustment. The footprint is a placeholder, not a vendor solid.

## Hardware and print setup

Check pivot alignment, coupler clearance, sensor cable routing, and connector clearance through the full ±60° rocker motion before powering a motor. Verify the lidar's mounting fasteners and screw engagement against the actual unit; do not bottom screws into the sensor. The STL and illustrative collision models are not print-fit or load validation. Guard moving pivots and pinch points.

## ROS 2

```bash
source /opt/ros/<distro>/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nodding_lidar_description
source install/setup.bash
# Slow continuous single-direction motor: 0.03 revolutions/s = 1.8 RPM.
ros2 launch nodding_lidar_description view.launch.py mode:=demo frequency_hz:=0.03
# Increase only if needed: 0.05 revolutions/s = 3 RPM.
ros2 param set /nodding_lidar_demo frequency_hz 0.05
# Stop that launch, then use the manual crank-angle GUI instead:
ros2 launch nodding_lidar_description view.launch.py mode:=gui
# Gazebo world with obstacles, mounted robot, lidar scan bridge, and RViz:
ros2 launch nodding_lidar_description simulation.launch.py
# The Gazebo default is also slow; reverse direction if needed:
ros2 launch nodding_lidar_description simulation.launch.py frequency_hz:=0.03 direction:=-1
# Reverse motor direction (optional; do not run simultaneously):
ros2 launch nodding_lidar_description view.launch.py mode:=demo direction:=-1
```

`mode:=demo` is the default and rotates the crank input continuously at `frequency_hz` (revolutions per second; default 0.03 = 1.8 RPM). Change the speed while it runs with `ros2 param set /nodding_lidar_demo frequency_hz <value>`; the node preserves the current crank phase and rejects speeds that exceed the URDF rocker velocity limit. The node calculates all three coupled joint positions for RViz. This is a visualization script only: it does not command a physical stepper motor. `mode:=gui` opens a **single crank-angle slider**, not independent joint sliders; it needs Tk (`python3-tk` on Ubuntu). `mode:=hardware` starts no joint-state source: publish measured, timestamped `pinion_joint` from an output encoder (preferred, especially at reversals). Run only one publisher for a given joint. Do not use the independent `joint_state_publisher_gui` simultaneously. The URDF is a tree for ROS visualization; Gazebo Sim 6 does not model this closed kinematic loop as a mechanically constrained linkage. Instead, the linkage plugin applies bounded PD-style joint forces to track the three calculated target positions. This is a visual/control approximation, not a rigid loop constraint or actuator-sizing model. Collisions and inertias are illustrative.

The replacement `meshes/rplidar_a1.STL` is already in metres, so its URDF visual uses scale `1`; the other generated meshes are in millimetres and use scale `0.001`. If replacing the lidar mesh with a millimetre export, change its visual scale to `0.001`.

`simulation.launch.py` drives the Gazebo linkage with the `nodding_lidar_linkage_system` plugin and defaults to 0.03 revolutions/s (1.8 RPM). It merges the calculated linkage targets with Gazebo's left/right wheel states on `/joint_states`, so `robot_state_publisher` can publish the wheel transforms. The fixed `imu_link` carries a Gazebo IMU sensor; its `sensor_msgs/msg/Imu` data is bridged to `/imu/data`. `/odom` is bridged from the Gazebo differential-drive system; `/cmd_vel`, `/tf`, `/scan`, and `/clock` are also bridged. The support platform is centered beneath the compact base footprint. Change speed at runtime with `ros2 param set /nodding_lidar_state frequency_hz 0.05`. Use `gazebo_gui:=false rviz:=false` for a headless server check. This simulation does not control physical hardware.

Configure the A1 driver to stamp `/scan` with frame `laser` and verify timestamps and `time_increment`. Deskew using TF at each ray time `header.stamp + i*time_increment` and accumulate transformed points into `base_link` (stationary rig) or an appropriate nonmoving world/odom frame (moving base). For each valid range, the ray in `laser` is `(r*cos(a), r*sin(a), 0)`. Wait for TF to bracket the full scan and discard out-of-range/invalid samples and self-returns. If the driver cannot provide reliable angular timing, slow the nod or use step-and-settle acquisition. The package supplies TF and a demo state source, not a scan driver or a cloud-assembler implementation.

## Validation status

The regression test checks four-bar closure and joint transforms at 1,441 crank phases. Physical fit, sensor mounting, print tolerances, and hardware operation still require validation on the actual assembly.
