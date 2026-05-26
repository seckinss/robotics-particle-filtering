# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

`particle_filter_localization` is a ROS Noetic package implementing Monte Carlo Localization (MCL) using a particle filter. A simulated robot navigates a 10×8m room and localizes itself using noisy AR tag observations. All 8 wall tags share ID=0, forcing the filter to use a multi-hypothesis sensor model.

## Build & Run

The preferred repo-root command is `./fullrun`; it creates/updates the catkin symlink, builds, sources the workspace, cleans old Gazebo/RViz processes, and launches the full stack.

```bash
# Full setup/build/launch wrapper from this repo root
./fullrun
```

Manual catkin commands are only needed when bypassing `./fullrun`. From the workspace root (`~/catkin_ws` or wherever it's symlinked):

```bash
# Build
cd ~/catkin_ws
catkin_make

# Source
source devel/setup.bash

# Run everything directly (simulation + localization + RViz)
roslaunch particle_filter_localization full.launch

# With a custom starting pose
roslaunch particle_filter_localization full.launch robot_x:=1.5 robot_y:=-1.0 robot_yaw:=0.7

# Teleop convenience wrapper from this repo root.
# Run this in a second terminal after the workspace is sourced.
./run
```

Launch files can be run individually:
- `simulation.launch` — Gazebo world + robot URDF only
- `localization.launch` — AR detector + particle filter + visualizer + RViz

## Architecture

### Data Flow

```
Gazebo ground-truth pose
        │
        ▼
ar_detector.py  ──── /ar_detection (ARDetection.msg) ──► particle_filter.py
                                                                │
/odom (nav_msgs/Odometry) ──────────────────────────────────────┘
                                                                │
                                                        /particles, /pf_pose,
                                                        /pf_path (published)
visualizer.py ──── /environment_markers (static, latched)
```

### Key Nodes

**`scripts/ar_detector.py`** — Simulated sensor. Subscribes to `/gazebo/model_states` for ground-truth pose, reads tag positions from `config/tag_map.yaml`, checks visibility within a 40° half-angle FOV at 6m max range, and publishes noisy (Gaussian) range+bearing as `ARDetection` messages at 5Hz.

**`scripts/particle_filter.py`** — Core algorithm. The `ParticleFilter` class implements:
- **Prediction**: Thrun et al. odometry motion model with 4 alpha noise parameters
- **Update**: Multi-hypothesis likelihood — for each particle, sum likelihoods across all 8 tags (since tag ID is ambiguous): `p(z|x) = (1/8) * Σ p_d(d_obs | d_i) * p_b(b_obs | b_i)` with independent Gaussian noise on distance and bearing
- **Resampling**: Low-variance (systematic) resampling with 5% random particle injection to avoid particle deprivation

**`scripts/visualizer.py`** — Publishes latched `MarkerArray` of the room outline and AR tag positions/orientations for RViz.

### Configuration

`config/filter_params.yaml` — All tunable parameters: particle count (1000), noise alphas (α1–α4), sensor noise (σ_distance=0.30m, σ_bearing=0.15rad), random injection fraction (5%), and minimum motion thresholds.

`config/tag_map.yaml` — Room dimensions and 8 AR tag poses (x, y, z=1.2m, facing angle). Tags are asymmetrically placed so bearing/range combinations are informative.

### Custom Message

`msg/ARDetection.msg`:
```
Header header
float64 distance   # range in meters (noisy)
float64 bearing    # in robot frame, 0=forward (noisy)
int32 tag_id       # always 0 — identity is hidden
```

After modifying this message, rebuild with `catkin_make`.

## Important Implementation Notes

- **Angle wrapping**: All bearing arithmetic must use `atan2` and wrap to `[-π, π]`. The particle filter uses explicit wrap in the bearing likelihood computation.
- **Coordinate frames**: The map frame is the global reference. A static `map→odom` transform is published by `localization.launch`. Robot pose in the filter is `[x, y, θ]` in the map frame.
- **Weight normalization**: Particle weights are normalized after the update step before resampling. If all weights collapse to zero (numerical underflow), the filter reinitializes uniformly.
- **Tag facing direction**: `tag_map.yaml` encodes each tag's `face` angle (direction the tag face points outward), used by the detector to check if the robot is on the visible side of a tag.
