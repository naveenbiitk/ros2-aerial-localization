import math

import pytest

from gnss_localization.navsat_to_enu import geodetic_delta_to_enu


def test_origin_maps_to_zero():
    origin = (33.778, -84.390, 300.0)
    assert geodetic_delta_to_enu(origin, *origin) == pytest.approx((0.0, 0.0, 0.0))


def test_small_geodetic_offset_maps_to_expected_enu():
    origin = (0.0, 0.0, 10.0)
    one_meter_in_degrees = math.degrees(1.0 / 6378137.0)
    east, north, up = geodetic_delta_to_enu(
        origin,
        one_meter_in_degrees,
        one_meter_in_degrees,
        12.5,
    )
    assert east == pytest.approx(1.0, rel=1.0e-6)
    assert north == pytest.approx(1.0, rel=1.0e-6)
    assert up == pytest.approx(2.5)


def test_nan_altitude_is_zero():
    origin = (33.778, -84.390, 300.0)
    _, _, up = geodetic_delta_to_enu(origin, 33.778, -84.390, math.nan)
    assert up == 0.0

