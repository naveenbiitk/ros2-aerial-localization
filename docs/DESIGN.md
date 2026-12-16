# Design Decisions

## Standard Message Boundary

The historical dataset stores LiDAR scans as
`livox_ros_driver2/msg/CustomMsg`; the selected Point-LIO port consumes
`sensor_msgs/msg/PointCloud2`.

`livox_pointcloud_adapter` preserves XYZ, reflectivity, per-point timing, laser
line, and Livox tag while isolating the estimator from the driver format.

## Third-Party Isolation

Point-LIO is imported with `vcstool` at a pinned commit. A patch removes an
unused dependency, fixes undefined behaviour and adds an optional velocity input.
Algorithm source is not mixed into maintained packages.

Only Livox interfaces required to deserialize recorded data are retained.

## Relocalization

`map_relocalization` loads and voxel-downsamples a PCD map, receives registered
Point-LIO scans, runs PCL ICP with the previous transform as an initial guess,
and publishes the aligned scan and `map -> odom` transform.

## GNSS Localization

The first valid `NavSatFix` becomes the local origin. Subsequent fixes are
projected into local ENU coordinates. Survey-grade deployments should replace
this approximation with GeographicLib or a projected CRS.

## Scope

Vehicle-specific ROS 1 control code was intentionally not migrated.
Localization remains vehicle-neutral through standard ROS messages.

