# Technical Results

## Dataset

The converted rosbag2 retained all 203,592 messages over 187.35 seconds.

| Stream | Messages |
|---|---:|
| Livox LiDAR | 1,872 |
| Livox IMU | 37,445 |
| BNO08x IMU | 37,354 |
| GNSS fixes | 3,532 |

## Runtime

The integration test produced `/livox/points`, `/aft_mapped_to_init`,
`/cloud_registered`, `/gnss/odom`, `/gnss/path`, and `/map_to_odom`.

Example GNSS local position:

```text
x: 4.774 m
y: 2.505 m
z: -0.919 m
```

Example Point-LIO odometry:

```text
position: [5.216, 3.585, 3.096] m
linear velocity: [0.558, 0.818, 0.325] m/s
```

The relocalization node loaded 14,968,630 map points and downsampled them to
89,176 ICP target points.

## Tests

Three GNSS projection tests pass:

- Origin maps to zero.
- A known angular offset maps to approximately one meter east/north.
- Invalid altitude does not propagate NaN.

