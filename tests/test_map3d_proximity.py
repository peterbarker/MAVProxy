'''
tests for placing DroneCAN proximity scans on the 3D map

AP_FLAKE8_CLEAN
'''

import math

from MAVProxy.modules.lib import mp_util
from MAVProxy.modules.mavproxy_map3d import proximity

LAT = -35.363261
LON = 149.165230
AMSL = 600.0


def offset_ne(pos):
    '''north, east, up of a (lat, lon, amsl) relative to the test origin'''
    (lat, lon, amsl) = pos
    distance = mp_util.gps_distance(LAT, LON, lat, lon)
    bearing = math.radians(mp_util.gps_bearing(LAT, LON, lat, lon))
    return (distance * math.cos(bearing), distance * math.sin(bearing), amsl - AMSL)


def assert_close(a, b, tol=0.05):
    assert all(abs(x - y) < tol for x, y in zip(a, b)), (a, b)


class FakeScan:
    def __init__(self, zones):
        self.first_zone_start_deg = -60.0
        self.zone_width_deg = 20.0
        self.min_range_m = 1.0
        self.max_range_m = 50.0
        self.zones = zones


def test_load_posts(tmp_path):
    f = tmp_path / "posts.scr"
    f.write_text("map circle -35.1 149.2 1.000000 blue\n"
                 "map icon -35.0 149.0 barrell\n"
                 "map circle -35.3 149.4 2.5 blue\n")
    assert proximity.load_posts(str(f)) == [(-35.1, 149.2, 1.0), (-35.3, 149.4, 2.5)]


def test_mounting():
    # forward-facing sensor, no correction
    assert_close(proximity.Mounting().sensor_to_body(10, 0, 0), (10, 0, 0))
    # right-facing sensor: its boresight is the body's +y
    assert_close(proximity.Mounting(90).sensor_to_body(10, 0, 0), (0, 10, 0))
    # upside-down: sensor right and down are body left and up
    assert_close(proximity.Mounting(0, True).sensor_to_body(0, 5, 2), (0, -5, -2))


def test_mounting_from_params():
    params = {'PRX1_TYPE': 2, 'PRX2_TYPE': 14, 'PRX2_ADDR': 3,
              'PRX2_YAW_CORR': 45, 'PRX2_ORIENT': 1}

    def get(name, default=None):
        return params.get(name, default)

    m = proximity.mounting_from_params(get, 3)
    assert m.yaw_correction_deg == 45
    assert m.upside_down
    # unknown sensor gets the default mounting
    m = proximity.mounting_from_params(get, 0)
    assert m.yaw_correction_deg == 0 and not m.upside_down


def test_cloud_points_attitude():
    # vehicle facing east: a point 10m ahead of a forward sensor is 10m east
    pose = proximity.VehiclePose(LAT, LON, AMSL, 0, 0, math.radians(90))
    cloud = proximity.PointCloud(0, [(10, 0, 0, -1.0), (float('nan'), 0, 0, 0)])
    points = proximity.cloud_points(cloud, proximity.Mounting(), pose)
    assert len(points) == 1
    (pos, target) = points[0]
    assert_close(offset_ne(pos), (0, 10, 0))
    assert target == proximity.TARGET_APPROACHING

    # pitched up 90 degrees: straight ahead is straight up
    pose = proximity.VehiclePose(LAT, LON, AMSL, 0, math.radians(90), 0)
    (pos, _) = proximity.cloud_points(cloud, proximity.Mounting(), pose)[0]
    assert_close(offset_ne(pos), (0, 0, 10))


def test_zone_wedges():
    pose = proximity.VehiclePose(LAT, LON, AMSL, 0, 0, 0)
    zones = [(proximity.TARGET_NONE, 0, float('nan'))] * 3 + \
            [(proximity.TARGET_STATIC, 10.0, 0.0)] + \
            [(proximity.TARGET_NONE, 0, float('nan'))] * 2
    wedges = proximity.zone_wedges(FakeScan(zones), proximity.Mounting(), pose)
    assert len(wedges) == 6
    (points, target) = wedges[3]
    assert target == proximity.TARGET_STATIC
    # apex at the sensor, arc from 0 to 20 degrees at 10m
    assert_close(offset_ne(points[0]), (0, 0, 0))
    assert_close(offset_ne(points[1]), (10, 0, 0))
    assert_close(offset_ne(points[-1]), (10 * math.cos(math.radians(20)), 10 * math.sin(math.radians(20)), 0))
    # clear zones are drawn to the maximum range
    (points, target) = wedges[0]
    assert target == proximity.TARGET_NONE
    assert abs(math.hypot(*offset_ne(points[1])[:2]) - 50) < 0.1


def test_point_cloud_assembler():
    a = proximity.PointCloudAssembler()
    key = (100, 0)
    assert a.add(key, 7, 1, 2, [(2, 0, 0, 0)]) is None
    assert a.add(key, 7, 0, 2, [(1, 0, 0, 0)]) == [(1, 0, 0, 0), (2, 0, 0, 0)]
    # a new scan discards an incomplete one
    assert a.add(key, 8, 0, 2, [(1, 0, 0, 0)]) is None
    assert a.add(key, 9, 0, 1, []) == []
    # bad indexes are ignored
    assert a.add(key, 10, 3, 2, []) is None


def test_velocity_target():
    assert proximity.velocity_target(float('nan')) == proximity.TARGET_MOTION_UNKNOWN
    assert proximity.velocity_target(-1) == proximity.TARGET_APPROACHING
    assert proximity.velocity_target(1) == proximity.TARGET_RECEDING
    assert proximity.velocity_target(0.1) == proximity.TARGET_STATIC


def test_persistent_cloud():
    cloud = proximity.PersistentCloud(cell_size=0.5, max_points=3)
    red = (1.0, 0.0, 0.0)
    a = (LAT, LON, AMSL)
    b = mp_util.gps_offset(LAT, LON, 10, 0) + (AMSL,)
    cloud.add([(a, red), (b, red)], now=100.0)
    # seeing the same place again replaces the point rather than adding one
    cloud.add([((LAT, LON, AMSL + 0.1), red)], now=104.0)
    points = cloud.points(now=105.0, persist_time=10.0)
    assert len(points) == 2
    alphas = sorted(colour[3] for (_, colour) in points)
    assert abs(alphas[0] - 0.5) < 1e-6    # b, seen 5s ago
    assert abs(alphas[1] - 0.9) < 1e-6    # a, refreshed 1s ago
    # expired points are dropped
    points = cloud.points(now=111.0, persist_time=10.0)
    assert len(points) == 1
    # the oldest points go first when the cloud is full
    for i in range(4):
        cloud.add([(mp_util.gps_offset(LAT, LON, 0, 5 * (i + 1)) + (AMSL,), red)], now=120.0 + i)
    assert len(cloud.cells) == 3
    assert all(seen >= 121.0 for (_, _, seen) in cloud.cells.values())
