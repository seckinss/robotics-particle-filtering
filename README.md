# Particle Filter Localization with AR Tags

ROS Noetic project for Monte Carlo Localization in a Gazebo room with ambiguous AR tag observations. The robot sees range and bearing to AR tags, but all tags share the same ID, so the particle filter must consider every tag as a possible source of each observation.

## What This Project Shows

- A mobile robot in a closed rectangular Gazebo room.
- 8 AR tags on the walls, 2 per wall.
- All AR tags have ID `0`.
- A particle filter estimating robot pose `(x, y, theta)`.
- A multi-hypothesis sensor model that sums likelihood over all 8 tags.
- RViz visualization of the room, tags, particles, odometry path, and filter estimate path.
- Custom WASD teleop controls.

## Package Layout

```text
config/
  filter_params.yaml      Particle filter and simulated detector parameters
  tag_map.yaml            Room bounds and known AR tag positions
launch/
  full.launch             Simulation + localization + RViz
  simulation.launch       Gazebo world and robot only
  localization.launch     AR detector, particle filter, visualizer, RViz
msg/
  ARDetection.msg         Simulated AR observation message
rviz/
  localization.rviz       RViz display config
scripts/
  ar_detector.py          Simulated AR detector from Gazebo ground truth
  particle_filter.py      Main particle filter implementation
  visualizer.py           Static room/tag RViz markers
  wasd_teleop.py          Custom WASD robot controller
urdf/
  robot.xacro             Differential-drive robot with camera
worlds/
  ar_room.world           Gazebo room and visual tag markers
run                       Convenience launcher
fullrun                   Full simulation launcher
```

## Requirements

- Ubuntu / WSL with ROS Noetic
- ROS catkin tools (`catkin_make`; `./fullrun` creates `~/catkin_ws` if needed)
- Gazebo ROS packages
- RViz
- Python dependencies available to ROS:
  - `numpy`
  - `yaml` / `PyYAML`

Install common ROS dependencies if needed:

```bash
sudo apt update
sudo apt install ros-noetic-gazebo-ros ros-noetic-rviz ros-noetic-xacro
```

## Quick Start

After installing the ROS dependencies, you can run the full project directly from this package folder:

```bash
./fullrun
```

`./fullrun` creates/updates the `~/catkin_ws/src/particle_filter_localization` symlink, runs `catkin_make`, sources the workspace, cleans old Gazebo/RViz processes, and launches the full stack.

To control robot in another terminal

```bash
./run
```

## Manual Setup

Manual setup is optional. Use it only if you want to run `roslaunch` yourself instead of using `./fullrun`.

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
ln -s <path-to-this-repo> particle_filter_localization
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

If you already copied the package instead of symlinking it, make sure your edited files are also copied into:

```text
~/catkin_ws/src/particle_filter_localization
```

Then rebuild:

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## Run The Project

The recommended way to start the full simulation, localization stack, and RViz is:

```bash
./fullrun
```

If you already did the manual setup and sourced the workspace, you can also run:

```bash
roslaunch particle_filter_localization full.launch
```

If an old copied package folder already exists in the workspace, `./fullrun` moves that folder to `~/catkin_ws/package_backups` and creates the symlink.

Before launching, `./fullrun` stops old Gazebo/RViz/full-launch processes so stale robots do not cause `SpawnModel: Failure - entity already exists`. To skip this cleanup, run:

```bash
FULLRUN_SKIP_CLEANUP=1 ./fullrun
```

`./run` is the teleop helper. It assumes your workspace is already built and sourced, and should be used from a second terminal while the full stack is running.

You can choose the robot start pose:

```bash
roslaunch particle_filter_localization full.launch robot_x:=1.5 robot_y:=-1.0 robot_yaw:=0.7
```

### Real camera detection (optional / bonus)

By default the detector is simulated (computed from Gazebo ground truth). You can
instead run **real fiducial detection** with OpenCV ArUco on the robot camera
image — same multi-hypothesis filter, just a real sensor:

```bash
# one-time: generate the marker texture
python3 scripts/make_aruco_marker.py
# then:
roslaunch particle_filter_localization full.launch use_real_camera:=true
```

This loads a world whose wall tags carry actual ArUco markers (all ID 0) and runs
`aruco_camera_detector.py` (cv2.aruco + cv_bridge, no extra packages) into the
unchanged particle filter.

## Control The Robot

Open a second terminal, source the workspace, then run the custom controller:

```bash
source ~/catkin_ws/devel/setup.bash
rosrun particle_filter_localization wasd_teleop.py
```

Or from the package folder:

```bash
./run
```

Controls:

```text
W       forward
S       backward
A       turn left
D       turn right
Space   stop
X       stop
Q/E     increase/decrease forward speed
Z/C     increase/decrease turning speed
Ctrl-C  quit
```

Important: the terminal running `wasd_teleop.py` must be focused. If Gazebo or RViz is focused, the robot will not receive keyboard input.

## What To Look For In RViz

- White rectangle: room boundary.
- Orange dots labeled `T0` to `T7`: AR tag locations.
- Blue particles: low-probability pose hypotheses.
- Red/purple particles: high-probability pose hypotheses.
- Red path: odometry-only trajectory.
- Blue path: particle filter estimate trajectory.
- Blue pose arrow: current particle filter pose estimate.
- Robot model: simulated robot.

At the beginning, particles are spread around the room. After driving and observing tags, wrong hypotheses should disappear and the particle cloud should converge near the true robot pose.

## Algorithm Summary

Each particle stores a possible robot pose:

```text
x, y, theta
```

Prediction uses odometry from `/odom`. The odometry delta is applied in the robot frame, so forward and backward motion are handled correctly.

The update step uses the ambiguous AR tag observation:

```text
z = distance, bearing, tag_id
```

Because every tag has ID `0`, the filter does not know which physical tag produced the detection. For every particle, the likelihood is:

```text
p(z | x_particle) = (1 / N_tags) * sum_i p(z | x_particle, tag_i)
```

This is the required multi-hypothesis sensor model. The implementation does not choose only the nearest tag.

After weighting particles, the filter performs low-variance resampling and injects a small number of random particles to avoid particle deprivation.

## Troubleshooting

If ROS cannot find the package:

```bash
cd ~/catkin_ws
source devel/setup.bash
rospack find particle_filter_localization
```

If ROS cannot find `wasd_teleop.py`:

```bash
chmod +x ~/catkin_ws/src/particle_filter_localization/scripts/wasd_teleop.py
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```