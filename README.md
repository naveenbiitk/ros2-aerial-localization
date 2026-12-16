# ROS 2 Aerial Localization

A modular ROS 2 Humble localization pipeline for aerial sensor data. It
combines Livox LiDAR, IMU, and GNSS measurements with LiDAR-inertial odometry
and PCD map relocalization.

## Highlights

- Migrated a ROS 1 LiDAR/IMU/GNSS workflow to ROS 2 Humble.
- Converted Livox packets into standard `sensor_msgs/PointCloud2`.
- Integrated Point-LIO behind standard PointCloud2 and IMU topics.
- Implemented PCL ICP relocalization against a prebuilt PCD map.
- Implemented GNSS-to-local-ENU odometry and path publication.
- Ported a BNO08x I2C IMU node from `rospy` to `rclpy`.
- Validated a 203,592-message dataset end to end.

## Results

![Point cloud of a tall building with the drone's estimated path in cyan](docs/media/building_run_front.jpg)

*Map and path (cyan) from a Point-LIO run on a Jetson Orin Nano, using a
recorded drone flight along a building facade. Colour shows laser return
intensity.*

| Recording | Platform | Length | Outcome |
|---|---|---:|---|
| Building flight 1 | Drone | 8 min 21 s | Tracks the full flight in 3 of 3 runs |
| Building flight 2 | Drone | 8 min 21 s | Tracks the full flight in 3 of 3 runs after a LiDAR rotation fix |
| Facade flights 1 to 4 | Drone | 2.5 to 16 min | All finish in 3 of 3 runs after the same fix, with height slips of 1 to 3 m |
| Garage top deck | Cart | 3 min 7 s | Closes the loop in 7 of 7 runs with `lidar_meas_cov: 0.001` |

### Four facade flights in one map

[![Coloured point cloud of a tall building turning through 360 degrees while four drone paths are drawn](docs/media/facade_map_360.gif)](docs/media/facade_map_360.mp4)

*One full turn around a map of 4.69 million points. Colour shows height. Dots
and lines show the estimated flight paths. Click for the
[30 s video](docs/media/facade_map_360.mp4).*

The map joins four recorded drone flights, each processed with Point-LIO on a
Jetson Orin Nano.

- **Height slips:** Point-LIO slid up or down the facade by about 2 m in one
  flight and 4.4 m in another, although each run finished. An earlier version
  of this map had those errors.
- **Correction:** each flight was aligned over time, offline, to an older map of
  the same building. Street, ledge, floor line and roof edge now agree to about
  0.2 m between flights, except one ledge in flight 3 that is 0.7 m off.
- **Filled areas:** about 3% of the points come from the older map.
- **Accuracy:** this shows how well the flights agree. There is no surveyed
  reference.
- **Configuration:** the LiDAR driver had levelled the points by 30 degrees, but
  not the IMU. Point-LIO diverged until `extrinsic_R` was corrected. See
  [Keeping localization alive](docs/ROBUST_LOCALIZATION.md).
- **Clean-up:** a partly scanned neighbouring building and stray points were
  removed.

### Building flight against RTK GPS

Position error over a path of about 238 m, after rigid SE(3) alignment without
scale. These numbers are preliminary.

| Run | RMSE | Horizontal RMSE | Vertical RMSE | Maximum |
|---|---:|---:|---:|---:|
| 1 | 1.53 m | 0.89 m | 1.24 m | 4.58 m |
| 2 | 1.53 m | 0.89 m | 1.24 m | 4.58 m |
| 3 | 1.53 m | 0.89 m | 1.24 m | 4.58 m |

With yaw-only alignment, the RMSE is 1.63 to 1.76 m. The recording does not say
whether the RTK solution was fixed, and the two heights differ by a few metres
near the ground, so part of the error may come from the reference.

<img src="docs/media/building_height_vs_rtk.png" width="640" alt="Height over time: Point-LIO estimate and RTK GPS reference">

### Garage: one setting removes a doubled map

![Start of the run in red and end of the run in cyan, before and after the change](docs/media/garage_before_after.jpg)

*Top view of the same area at the start (red) and end (cyan) of the run. White
means they line up.*

| | `lidar_meas_cov: 0.01` | `lidar_meas_cov: 0.001` |
|---|---:|---:|
| Runs | 1 | 7, with other settings varied |
| Horizontal RMSE against GNSS | 4.56 m | 0.45 to 0.55 m |
| Gap between start and end of the path | 11.2 m | 0.02 to 1.05 m |

The reference here is ordinary GNSS, not RTK, so this shows agreement between
two paths, not absolute accuracy. GNSS height drifted by about 8 m and is not
scored. The 0.02 m result and the right-hand image also used a 0.5 m point
filter instead of the default 0.1 m; all three runs with that filter gave the
same path.

![Garage map with the cart's path in cyan](docs/media/garage_run.jpg)

### Load on the Jetson Orin Nano

Recordings were played at normal speed in the MAXN_SUPER power mode. CPU is the
highest process average seen; 100% is one core.

| Recording | Point filter | Point-LIO CPU | Peak memory |
|---|---:|---:|---:|
| Building flight 1 | 0.1 m | 82% | 555 MB |
| Garage | 0.1 m | 89% | 621 MB |
| Garage | 0.5 m | 60% | 180 MB |

### Earlier maps

![Orbit around a building point cloud](docs/media/archive_building_a_orbit.gif)

| | |
|---|---|
| ![Second building](docs/media/archive_building_b.jpg) | ![First building from above](docs/media/archive_building_a_top.jpg) |

[Orbit video](docs/media/archive_building_a_orbit.mp4)

*Rendered from maps made with Point-LIO on ROS 1 in 2023. They are not output of
this ROS 2 pipeline.*

### Known limits

- On the facade flights, height still slips by 1 to 3 m, and poses can arrive
  seconds late near the ground.
- `aerial_fusion` fuses Point-LIO, aircraft velocity and GNSS. Map relocalization
  is not part of it yet.
- Map relocalization is not reliable yet. In one garage run with
  `lidar_meas_cov: 0.001` it never settled (final ICP fitness 8.8; lower is
  better). In one run with 0.01 it settled only in about the last 45 seconds
  (0.04 to 0.17). The cause is not known.
- The recordings are not public.

## Architecture

```mermaid
flowchart LR
    Bag["rosbag2 or live sensors"] --> Livox["Livox CustomMsg"]
    Livox --> Adapter["livox_pointcloud_adapter"]
    Adapter -->|PointCloud2| LIO["Point-LIO"]
    IMU["sensor_msgs/Imu"] --> LIO
    GNSS["sensor_msgs/NavSatFix"] --> ENU["gnss_localization"]
    LIO -->|registered cloud and odometry| Reloc["map_relocalization"]
    Map["PCD map"] --> Reloc
    ENU --> Outputs["Navigation outputs"]
    Reloc --> Outputs
```

## Maintained Packages

| Package | Language | Purpose |
|---|---|---|
| `livox_pointcloud_adapter` | C++ | Converts Livox packets to PointCloud2 with per-point timing |
| `map_relocalization` | C++ | Loads a PCD map, runs ICP, and publishes `map -> odom` |
| `gnss_localization` | Python | Publishes local ENU odometry and path |
| `aerial_fusion` | Python | Fuses LiDAR odometry, aircraft velocity and GNSS, and rejects failures |
| `bno08x_driver` | Python | Publishes BNO08x IMU, magnetic field, and diagnostics |
| `aerial_bringup` | Python launch | Runs playback and the integrated localization pipeline |
| `livox_ros_driver2` | ROS interfaces | Minimal attributed definitions for historical bags |

Point-LIO is an external dependency and is not presented as original work.

## Tested Platform

- Ubuntu 22.04
- ROS 2 Humble
- ARM64
- PCL 1.12

## Setup

```bash
sudo apt install python3-colcon-common-extensions python3-vcstool

git clone https://github.com/naveenbiitk/ros2-aerial-localization.git
cd ros2-aerial-localization

vcs import . < dependencies.repos
git -C src/third_party/point_lio_ros2 apply \
  ../../../patches/point_lio_ros2.patch

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

The patch removes an unused `pcl_ros` dependency from the selected Point-LIO
port, fixes undefined behaviour and lost timestamp fractions, and adds an
optional aircraft velocity input (`aiding.enable`, off by default).

## Dataset

Large bags and PCD maps are excluded from Git. Place assets at:

```text
data/
├── bags/garage_cart_1_alt_fixed/
└── maps/garage.pcd
```

The tested dataset contained 203,592 messages over 187.35 seconds.

## Run

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch aerial_bringup garage_dataset.launch.py
```

Replay a facade flight with fusion:

```bash
ros2 launch aerial_bringup facade_dataset.launch.py bag_path:=/path/to/rosbag2
```

Start the pipeline and the saved SLAM RViz view together:

```bash
ros2 launch aerial_bringup garage_dataset.launch.py rviz:=true
```

Use the map relocalization view:

```bash
ros2 launch aerial_bringup garage_dataset.launch.py \
  rviz:=true \
  rviz_config:=$(ros2 pkg prefix aerial_bringup)/share/aerial_bringup/rviz/relocalization.rviz
```

Custom assets can be supplied directly:

```bash
ros2 launch aerial_bringup garage_dataset.launch.py \
  bag_path:=/absolute/path/to/rosbag2 \
  map_path:=/absolute/path/to/map.pcd
```

## Verified Outputs

| Topic | Type |
|---|---|
| `/livox/points` | `sensor_msgs/msg/PointCloud2` |
| `/aft_mapped_to_init` | `nav_msgs/msg/Odometry` |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` |
| `/gnss/odom` | `nav_msgs/msg/Odometry` |
| `/gnss/path` | `nav_msgs/msg/Path` |
| `/map_to_odom` | `nav_msgs/msg/Odometry` |

See [Technical Results](docs/RESULTS.md),
[Design Decisions](docs/DESIGN.md) and
[Keeping localization alive on facade flights](docs/ROBUST_LOCALIZATION.md).

## Test

```bash
colcon test
colcon test-result --verbose
```

## Credits

[Point-LIO](https://github.com/hku-mars/Point-LIO) is the work of its authors at
the HKU MARS Lab. This repository uses the
[ROS 2 port by dfloreaa](https://github.com/dfloreaa/point_lio_ros2) and adds the
sensor adapter, relocalization, GNSS, IMU driver and launch packages.

See [NOTICE](NOTICE) for third-party licenses and links.
