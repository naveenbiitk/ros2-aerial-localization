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

vcs import src < dependencies.repos
git -C src/third_party/point_lio_ros2 apply \
  ../../../patches/point_lio_ros2.patch

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

The patch removes an unused `pcl_ros` dependency from the selected Point-LIO
port. It does not change the algorithm.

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

See [Technical Results](docs/RESULTS.md) and
[Design Decisions](docs/DESIGN.md).

## Test

```bash
colcon test
colcon test-result --verbose
```

See [NOTICE](NOTICE) for third-party licenses and links.
