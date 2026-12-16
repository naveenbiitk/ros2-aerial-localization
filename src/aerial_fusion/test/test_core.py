"""Failure-injection tests on a synthetic flight. No ROS needed."""
from aerial_fusion.core import (DEGRADED, FusionCore, matrix_to_quat, Params,
                                quat_to_matrix, TRACKING, valid_fix,
                                ypr_to_matrix)
import numpy as np

MOUNT = (3.0, 25.0, -2.0)
FRAME = ypr_to_matrix(40.0, -25.0, 5.0)  # LiDAR odometry frame to ENU


def truth(t):
    """Return position and velocity: 20 s hover, then slow motion."""
    if t < 20.0:
        return np.zeros(3), np.zeros(3)
    s = t - 20.0
    return (np.array([s, 3 * np.sin(0.2 * s), 0.3 * s]),
            np.array([1.0, 0.6 * np.cos(0.2 * s), 0.3]))


def fly(end=60.0, lidar=None, air=None, second=True, drop=None, gnss=None):
    """Run a flight. Hooks change the data. Return filter, errors, steps."""
    core = FusionCore(Params(mount_ypr_deg=MOUNT))
    body = ypr_to_matrix(30.0, 0.0, 0.0)
    rot = FRAME.T @ body @ ypr_to_matrix(*MOUNT)
    track, states = [], []
    for k in range(int(end * 50)):
        t = 100.0 + k * 0.02
        p, v = truth(t - 100.0)
        core.add_attitude(t, matrix_to_quat(body))
        core.add_velocity(t, v if air is None else air(t - 100.0, v))
        if second:
            core.add_second_velocity(t, v)
        if gnss is not None and k % 5 == 0:
            core.add_gnss(t, gnss(t - 100.0, p))
        if k % 5 == 3 and not (drop and drop[0] < t - 100.0 < drop[1]):
            q = p if lidar is None else lidar(t - 100.0, p)
            core.add_lidar(t, FRAME.T @ q, matrix_to_quat(rot))
        out = core.pose(t)
        track.append(np.r_[t - 100.0, out[0], np.linalg.norm(out[0] - p)])
        states.append(core.state)
    track = np.array(track)
    steps = np.linalg.norm(np.diff(track[:, 1:4], axis=0), axis=1)
    return core, track[:, 4], steps, states


def test_clean_flight_tracks():
    core, error, _, states = fly()
    assert error.max() < 0.3
    assert states[-1] == TRACKING and core.counts['faults'] == 0


def test_hover_jump_is_rejected():
    jump = np.array([60.0, -50.0, 30.0])
    core, error, steps, states = fly(
        lidar=lambda t, p: p + (jump if t > 12 else 0))
    assert error.max() < 0.5 and steps.max() < 0.1
    assert core.counts['faults'] == 1 and states[-1] == TRACKING


def test_runaway_is_rejected():
    _, error, steps, states = fly(
        lidar=lambda t, p: p + np.array([4.0, 2.0, 0]) * max(0.0, t - 12))
    # one scan of a 4.5 m/s runaway is 0.45 m and cannot be judged alone
    assert error.max() < 0.5 and steps.max() < 0.3
    assert states[-1] == DEGRADED


def test_slow_drift_is_bounded():
    _, error, _, _ = fly(
        end=80.0,
        lidar=lambda t, p: p + np.array([0, 0, 0.5]) * max(0.0, t - 12))
    assert error.max() < 4.0


def test_second_velocity_outvotes_a_bad_aircraft_velocity():
    def air(t, v):
        return v + (np.array([3.0, 0, 0]) if 30 < t < 40 else 0)
    core, error, _, _ = fly(air=air)
    assert error.max() < 1.5
    assert core.counts['faults'] == 0


def test_lidar_outage_is_bridged():
    _, error, _, states = fly(drop=(25, 40))
    assert error.max() < 0.5 and states[-1] == TRACKING


def test_bad_samples_do_not_poison_the_filter():
    def lidar(t, p):
        return p * np.nan if 30 < t < 30.5 else p

    def air(t, v):
        return v * np.nan if 35 < t < 35.2 else v
    _, error, _, _ = fly(lidar=lidar, air=air)
    assert np.isfinite(error).all() and error.max() < 0.5


def test_gnss_moves_only_the_map_offset():
    bias = np.array([4.0, -3.0, 8.0])
    plain = fly()[0].pose()[0]
    core, _, _, _ = fly(gnss=lambda t, p: p + bias)
    assert np.allclose(core.pose()[0], plain)
    assert np.allclose(core.offset, bias, atol=0.5)


def test_gnss_outlier_is_rejected():
    core, _, _, _ = fly(
        gnss=lambda t, p: p + (1000.0 if 30 < t < 35 else 0.0))
    assert np.linalg.norm(core.offset) < 0.5
    assert core.counts['gnss_rejected'] > 0


def test_long_lidar_loss_keeps_moving():
    _, error, steps, states = fly(end=120.0, drop=(25, 200))
    assert error.max() < 0.5 and steps.max() < 0.1
    assert states[-1] == DEGRADED


def test_jump_after_a_gap_is_not_trusted():
    _, error, steps, _ = fly(
        drop=(30, 31),
        lidar=lambda t, p: p + (np.array([1.0, 0, 0]) if t > 31.15 else 0))
    assert error.max() < 0.3 and steps.max() < 0.1


def test_no_velocity_means_no_recovery():
    core = FusionCore(Params(mount_ypr_deg=MOUNT))
    core.add_velocity(0.0, np.zeros(3))
    core.add_attitude(0.0, (0, 0, 0, 1))
    for k in range(1, 100):
        core.add_attitude(k * 0.1, (0, 0, 0, 1))
        core.add_lidar(k * 0.1, np.array([k * 1.0, 0, 0]), (0, 0, 0, 1))
    assert core.state == DEGRADED and core.counts['lidar_used'] == 0


def test_attitude_follows_the_aircraft_without_lidar():
    core = fly(drop=(25, 200))[0]
    turned = ypr_to_matrix(120.0, 0.0, 0.0)
    t = core.velocity.t[-1] + 0.02
    core.add_attitude(t, matrix_to_quat(turned))
    core.add_velocity(t, np.zeros(3))
    assert np.allclose(core.pose(t)[1], turned, atol=1e-6)


def test_quaternion_round_trip():
    for ypr in ((0, 0, 0), (180, 0, 0), (0, 180, 0), (0, 0, 180),
                (120, 80, -170), (-91, 28.7, 0.9)):
        m = ypr_to_matrix(*ypr)
        assert np.allclose(quat_to_matrix(matrix_to_quat(m)), m, atol=1e-9)


def test_fix_validation():
    assert valid_fix(33.0, -84.0)
    assert not valid_fix(0.0, 0.0)
    assert not valid_fix(float('nan'), -84.0)
    assert not valid_fix(33.0, -84.0, status=-1)


def fly_with_compass(error_deg, end=90.0, gnss=None, second=None, drop=None,
                     speed=1.0):
    """Fly with a heading error error_deg(t). Return filter and track."""
    core = FusionCore(Params(mount_ypr_deg=MOUNT))
    body = ypr_to_matrix(30.0, 0.0, 0.0)
    rot = FRAME.T @ body @ ypr_to_matrix(*MOUNT)
    out = []
    for k in range(int(end * 50)):
        t = 100.0 + k * 0.02
        p, v = (speed * a for a in truth(t - 100.0))
        wrong = ypr_to_matrix(error_deg(t - 100.0), 0, 0)
        core.add_attitude(t, matrix_to_quat(wrong @ body))
        core.add_gyro(t, np.zeros(3))
        core.add_velocity(t, wrong @ v)
        core.add_second_velocity(t, v if second is None else second(t, v))
        if k % 10 == 0:
            core.add_gnss(t, p if gnss is None else gnss(t, p))
        if k % 5 == 3 and not (drop and drop[0] < t - 100.0 < drop[1]):
            core.add_lidar(t, FRAME.T @ p, matrix_to_quat(rot))
        odom, world = core.pose(t), core.map_pose(t)
        aid = core.lidar_rotation(t)
        out.append(np.r_[t - 100.0, odom[0], world[0] - p,
                         matrix_to_quat(odom[1]),
                         np.linalg.norm(world[1] - body),
                         np.nan if aid is None else
                         np.degrees(np.arctan2(aid[1, 0], aid[0, 0]))])
    return core, np.array(out)


def test_wrong_compass_turns_only_the_map():
    for error in (51.0, -51.0, 170.0):
        for drop in (None, (22, 200)):
            core, out = fly_with_compass(lambda t: error, drop=drop, speed=3.0)
            assert core.counts['heading_fixes'] == 1
            assert abs(np.degrees(core.yaw_error) + error) < 3.0
            assert np.linalg.norm(np.diff(out[:, 1:4], axis=0),
                                  axis=1).max() < 0.15  # no step in odom
            assert np.abs(np.diff(out[:, 7:11], axis=0)).max() < 0.01
            late = out[out[:, 0] > 40]
            assert np.linalg.norm(late[:, 4:7], axis=1).max() < 3.0
            assert late[:, 11].max() < 0.1


def test_compass_that_corrects_itself_does_not_turn_the_output():
    for ramp in (0.02, 0.3):
        core, out = fly_with_compass(
            lambda t: 50.0 * min(max(50.0 + ramp - t, 0.0), ramp) / ramp)
        assert core.counts['heading_fixes'] == 1
        assert core.counts['heading_jumps'] == 1
        assert abs(np.degrees(core.yaw_jump + core.yaw_error)) < 4.0
        assert np.abs(np.diff(out[:, 7:11], axis=0)).max() < 0.05
        late = out[out[:, 0] > 40]
        assert np.linalg.norm(late[:, 4:7], axis=1).max() < 3.0


def test_compass_jump_never_reaches_point_lio():
    _, out = fly_with_compass(lambda t: 51.0 if t > 10 else 0.0, end=15.0)
    aid = out[:, 12]
    assert np.nanmax(aid) - np.nanmin(aid) < 1.0
    assert np.isfinite(aid[-100:]).all()


def test_rolling_aircraft_is_not_a_compass_jump():
    core = FusionCore(Params(mount_ypr_deg=MOUNT))
    mount = ypr_to_matrix(*MOUNT)
    for k in range(400):
        t = k * 0.01
        roll = 40.0 * np.sin(1.5 * t)
        rate = np.radians([60.0 * np.cos(1.5 * t), 0, 0])
        core.add_attitude(t, matrix_to_quat(ypr_to_matrix(20.0, 30.0, roll)))
        core.add_gyro(t, mount.T @ rate)
    assert core.counts['heading_jumps'] == 0 and core.heading_steady


def test_wrong_gnss_velocity_alone_does_not_turn_the_map():
    turn = ypr_to_matrix(40.0, 0, 0)
    core, _ = fly_with_compass(lambda t: 0.0, second=lambda t, v: turn @ v)
    assert core.counts['heading_fixes'] == 0


def test_gnss_outlier_at_a_heading_fix_is_ignored():
    core, out = fly_with_compass(
        lambda t: 50.0,
        gnss=lambda t, p: p + (500.0 if int(t * 5) % 7 == 0 else 0.0))
    assert core.counts['heading_fixes'] == 1
    assert np.linalg.norm(out[-1, 4:7]) < 2.0


def test_good_compass_is_left_alone():
    core, _ = fly_with_compass(lambda t: 5.0 * np.sin(0.1 * t))
    assert core.yaw_jump == 0.0 and core.yaw_error == 0.0


def test_gnss_position_must_confirm_the_heading_error():
    turn = ypr_to_matrix(16.0, 0, 0)
    small = ypr_to_matrix(2.0, 0, 0)
    core, _ = fly_with_compass(lambda t: 0.0, speed=3.0,
                               second=lambda t, v: turn @ v,
                               gnss=lambda t, p: small @ p)
    assert core.counts['heading_fixes'] == 0


def test_gyro_gap_during_a_compass_jump():
    core = FusionCore(Params(mount_ypr_deg=MOUNT))
    headings = []
    for k in range(600):
        t = k * 0.01
        core.add_attitude(t, matrix_to_quat(
            ypr_to_matrix(50.0 if t > 3.1 else 0.0, 0, 0)))
        if not 3.0 < t < 3.2:
            core.add_gyro(t, np.zeros(3))
        aid = core.lidar_rotation(t)
        if aid is not None:
            headings.append(np.degrees(np.arctan2(aid[1, 0], aid[0, 0])))
    assert np.ptp(headings) < 1.0 and len(headings) > 350


def test_long_gyro_gap_stops_the_aiding_for_a_while():
    core = FusionCore(Params(mount_ypr_deg=MOUNT))
    sent = []
    for k in range(600):
        t = k * 0.01
        core.add_attitude(t, (0, 0, 0, 1))
        if not 3.0 < t < 4.0:
            core.add_gyro(t, np.zeros(3))
        sent.append(core.lidar_rotation(t) is not None)
    assert not any(sent[310:435]) and all(sent[450:])


def test_late_scan_keeps_the_correction_of_its_own_time():
    core, _ = fly_with_compass(lambda t: 51.0 if t > 10 else 0.0, end=11.5)
    for t in (109.9, 111.4):
        assert np.allclose(core._body_rotation(t), ypr_to_matrix(30.0, 0, 0),
                           atol=1e-3)


def test_heading_fix_keeps_the_height_and_gnss_smoothing():
    def gnss(t, p):  # mostly wrong heights, too far away to be accepted
        return p + np.array([0, 0, 100.0 if int(t * 5) % 10 > 2 else 0.0])
    core, out = fly_with_compass(lambda t: 50.0, gnss=gnss)
    assert core.counts['heading_fixes'] == 1
    assert np.abs(out[:, 6]).max() < 1.0
