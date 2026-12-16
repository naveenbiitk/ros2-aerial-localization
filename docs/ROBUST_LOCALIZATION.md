# Keeping localization alive on facade flights

Four recorded drone flights along a tall building made Point-LIO lose track.
This page gives the cause, what was changed, the results and the limits.

## Cause

The LiDAR driver had levelled the points by 30 degrees of pitch but left the IMU
alone. Point-LIO was told that both shared one orientation. It drifted by metres,
or diverged by kilometres, as soon as the drone turned.

- In the raw points the ground is level. At the same moment the accelerometer
  says the sensor is tilted by 29.5 degrees.
- Correcting `extrinsic_R` by that rotation fixes it. The opposite rotation
  diverges (one run).
- The garage and building flight 1 recordings do not have this mismatch, and
  they always worked.

Check a new recording before using it:

```bash
python3 tools/check_lidar_frame.py /path/to/rosbag2
```

## Changes

| Part | What it does |
|---|---|
| `config/point_lio_levelled.yaml` | Point-LIO settings with the corrected `extrinsic_R` |
| `aerial_fusion` | Fuses LiDAR odometry, aircraft velocity, attitude and GNSS |
| `patches/point_lio_ros2.patch` | Optional aircraft velocity input and local map restart, plus fixes for undefined behaviour and lost timestamp fractions |
| `launch/facade_dataset.launch.py` | Runs all of it on a recording |

`aerial_fusion` moves the pose with the aircraft velocity and corrects it with
LiDAR displacements. Each displacement is first compared with the aircraft
velocity over 0.5 to 10 s. If they disagree, GNSS velocity decides which one to
distrust. A jump or restart of Point-LIO therefore does not reach the output.

It also handles a wrong compass. In flight 4 the aircraft heading was off by
about 52 degrees for the first 138 s and then corrected itself within 0.3 s.

- A sudden heading change that the gyro does not see is removed.
- A constant heading error is found from the direction of travel. GNSS velocity
  and GNSS position must both show it.
- The correction turns only the map frame. `/fused/odom` stays continuous;
  `/fused/enu` may step once.

| Topic | Meaning |
|---|---|
| `/fused/odom` | Continuous pose. Use it for anything that cannot take a jump |
| `/fused/enu` | The same pose in a local ENU frame, slowly tied to GNSS |
| `/fused/status` | State, rejected scans and heading corrections, as JSON |
| `/fused/aiding` | Velocity and attitude for Point-LIO |

## Results

Recordings were replayed at normal speed on a Jetson Orin Nano. The table gives
the largest error after one rigid alignment per run, horizontal / vertical, in
metres.

| Flight | Length | Wrong `extrinsic_R`, 0.001 | Corrected, 0.001, no aiding | Corrected, 0.001, aiding: Point-LIO | Same runs: `/fused/odom` |
|---|---:|---:|---:|---:|---:|
| 1 | 2 min 27 s | 6.2 / 5.6 | 0.8 / 2.8 | 0.7 / 1.4 | 1.0 / 1.3 |
| 2 | 9 min 6 s | 6.5 / 6.8 | 0.9 / 1.8 | 1.5 / 3.2 | 0.5 / 3.1 |
| 3 | 3 min 7 s | 10.8 / 7.9 | 0.8 / 4.1 | 0.6 / 0.9 | 0.7 / 0.9 |
| 4 | 16 min 17 s | not run | 0.9 / 2.1 | 1.2 / 1.8 | 2.5 / 2.8 |

0.001 is `lidar_meas_cov`. The two aiding columns show the worst of three runs.
The other two columns are single runs. One of the three aiding runs used an
earlier version of the heading check.

- All four flights finish in all three runs.
- With `lidar_meas_cov: 0.01` and the wrong rotation, flights 1 to 3 diverge by
  kilometres. With the corrected rotation and no aiding, flight 4 still diverges
  at that setting.
- On the same Point-LIO output, the heading check lowers the largest horizontal
  error of `/fused/odom` in flight 4 from 17.3 m to 2.2 m. It stayed inactive in
  flights 1 to 3.
- In flight 4, `/fused/enu` is wrong by up to about 14 m until the drone has moved
  far enough to find the heading error, 62 s after the start. After 70 s the
  largest horizontal error is 2.2 m.

Earlier recordings:

| Recording | Result with these changes |
|---|---|
| Building flight 2 | Finishes in 3 of 3 runs with the corrected rotation. Before, it diverged. Largest difference to ordinary GNSS: 2.2 m horizontal, 5.1 m vertical |
| Building flight 1 | Unchanged: 0.89 m horizontal RMSE against RTK (one run) |
| Garage | Unchanged: 0.47 m horizontal RMSE against GNSS (one run) |

**Reference.** There is no RTK or survey for the facade flights. The scans of each
flight were matched every 2 s to an older map of the same building, and that path
is the reference. It shows height slips that GNSS cannot show beside a tall wall.
It is not independent ground truth: it inherits errors of the older map, and it is
weaker where that map has gaps.

## Limits

- **Height still slips by 1 to 3 m.** The facade repeats vertically and the
  sensor often sees only one wall. Aiding helps in flights 1 and 3 but not
  clearly in flight 2. Matching to a map during flight would be the next step.
- **Not always real time.** Poses usually arrive within 0.05 s. Near the ground in
  flight 1 they were up to 16 s late, with three replays sharing the computer.
- **Fusion is not always better than Point-LIO.** In flight 4 it is worse. Its use
  is that the output keeps moving and does not jump when Point-LIO fails.
- The fusion node uses 53 to 64% of one core, and Point-LIO 71 to 99%.
- Everything was tested on recordings, never in flight. Do not use it for flight
  control.
- All four flights are of one building, and the settings were chosen on them.

## Review

A second AI model (Codex, GPT-6.3 Astra) reviewed the code three times. It found
unsafe memory use during map restarts, motion lost in long LiDAR outages, output
jumps after heading fixes and false compass faults. Each was fixed and most have a
test. Its last verdict was "ready after fixes"; those fixes were made
afterwards and have not been reviewed again.

Its open suggestions are to stress-test the map restart under a memory checker
and to log how well flight 3 constrains height.
