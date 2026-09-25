'''
Proximity sensor data for the 3D map: DroneCAN obstacle sensor scans
(dronecan.sensors.proximity.SectorScan and PointCloud) and the posts
seen by ArduPilot's simulated proximity sensors.

The DroneCAN messages are received directly from a CAN interface with
pydronecan, e.g. "mcast:0" for the SITL multicast CAN bus, or
"mavcan:<mavlink url>" to forward CAN over MAVLink.

Scans are in the sensor frame (x forward along the boresight, y right,
z down). They are placed in the world the way the autopilot places
them: rotated by PRXn_YAW_CORR (and flipped if PRXn_ORIENT is
upside-down), then by the vehicle attitude.

AP_FLAKE8_CLEAN
'''

import math
import os
import threading
import time

from pymavlink.rotmat import Matrix3, Vector3

from MAVProxy.modules.lib import mp_util

# DroneCAN proximity TYPE on the autopilot
PRX_TYPE_DRONECAN = 14
PRX_MAX_INSTANCES = 4

# dronecan.sensors.proximity.Zone target values
TARGET_NONE = 0
TARGET_MOTION_UNKNOWN = 1
TARGET_STATIC = 2
TARGET_APPROACHING = 3
TARGET_RECEDING = 4

# how finely zone wedges are drawn
ZONE_ARC_STEP_DEG = 4.0

# data older than this is no longer shown
STALE_TIME = 2.0

# persistent point clouds keep one point per cell of this size (metres)
PERSIST_CELL_SIZE = 0.5
PERSIST_MAX_POINTS = 10000

DEFAULT_POSTS_FILE = "/tmp/post-locations.scr"


def load_posts(filename=DEFAULT_POSTS_FILE):
    '''read posts from a SITL post-locations script, which contains
    "map circle LAT LON RADIUS COLOUR" lines. Returns [(lat, lon, radius)]'''
    posts = []
    with open(filename) as f:
        for line in f:
            words = line.split()
            if len(words) < 5 or words[0] != 'map' or words[1] != 'circle':
                continue
            try:
                posts.append((float(words[2]), float(words[3]), float(words[4])))
            except ValueError:
                continue
    return posts


class Mounting:
    '''how the autopilot applies a proximity sensor's mounting'''
    def __init__(self, yaw_correction_deg=0.0, upside_down=False):
        self.yaw_correction_deg = yaw_correction_deg
        self.upside_down = upside_down

    def sensor_to_body(self, x, y, z):
        '''sensor frame point to body frame'''
        if self.upside_down:
            y = -y
            z = -z
        yaw = math.radians(self.yaw_correction_deg)
        c = math.cos(yaw)
        s = math.sin(yaw)
        return (x * c - y * s, x * s + y * c, z)


def mounting_from_params(get_param, sensor_id):
    '''find the PRXn instance which is a DroneCAN sensor with address
    sensor_id, and return its Mounting'''
    for i in range(1, PRX_MAX_INSTANCES + 1):
        if get_param('PRX%u_TYPE' % i, None) != PRX_TYPE_DRONECAN:
            continue
        if int(get_param('PRX%u_ADDR' % i, 0) or 0) != sensor_id:
            continue
        return Mounting(float(get_param('PRX%u_YAW_CORR' % i, 0) or 0),
                        int(get_param('PRX%u_ORIENT' % i, 0) or 0) == 1)
    return Mounting()


class VehiclePose:
    def __init__(self, lat, lon, amsl, roll, pitch, yaw):
        self.lat = lat
        self.lon = lon
        self.amsl = amsl
        self.body_to_ned = Matrix3()
        self.body_to_ned.from_euler(roll, pitch, yaw)

    def body_to_world(self, x, y, z):
        '''body frame offset to (lat, lon, amsl)'''
        ned = self.body_to_ned * Vector3(x, y, z)
        (lat, lon) = mp_util.gps_offset(self.lat, self.lon, ned.y, ned.x)
        return (lat, lon, self.amsl - ned.z)


def target_colour(target):
    '''RGB colour for a zone target'''
    if target == TARGET_NONE:
        return (0.2, 0.9, 0.3)
    if target == TARGET_APPROACHING:
        return (1.0, 0.15, 0.1)
    if target == TARGET_RECEDING:
        return (0.2, 0.5, 1.0)
    return (1.0, 0.8, 0.1)


def velocity_target(radial_velocity, threshold=0.2):
    '''classify a radial velocity the same way as a Zone target'''
    if radial_velocity is None or math.isnan(radial_velocity):
        return TARGET_MOTION_UNKNOWN
    if radial_velocity < -threshold:
        return TARGET_APPROACHING
    if radial_velocity > threshold:
        return TARGET_RECEDING
    return TARGET_STATIC


class SectorScan:
    '''a received SectorScan, in plain python types'''
    def __init__(self, msg):
        self.sensor_id = msg.sensor_id
        self.status = msg.status
        self.first_zone_start_deg = msg.first_zone_start_deg
        self.zone_width_deg = msg.zone_width_deg
        self.min_range_m = msg.min_range_m
        self.max_range_m = msg.max_range_m
        self.zones = [(z.target, z.range_m, z.radial_velocity_m_s) for z in msg.zones]
        self.received = time.time()


class PointCloud:
    '''a complete PointCloud scan: [(x, y, z, radial_velocity)]'''
    count = 0

    def __init__(self, sensor_id, points):
        self.sensor_id = sensor_id
        self.points = points
        self.received = time.time()
        # lets a consumer tell scans apart
        PointCloud.count += 1
        self.seq = PointCloud.count


class PersistentCloud:
    '''world-frame points accumulated over many scans, each fading out
    over persist_time seconds.  Points are merged on a grid so that
    repeatedly seeing the same thing doesn't grow the cloud'''
    def __init__(self, cell_size=PERSIST_CELL_SIZE, max_points=PERSIST_MAX_POINTS):
        self.cell_size = cell_size
        self.max_points = max_points
        self.origin = None
        self.cells = {}

    def _cell(self, lat, lon, amsl):
        if self.origin is None:
            self.origin = (lat, lon)
        (lat0, lon0) = self.origin
        north = math.radians(lat - lat0) * mp_util.radius_of_earth
        east = math.radians(lon - lon0) * mp_util.radius_of_earth * math.cos(math.radians(lat0))
        return (int(math.floor(north / self.cell_size)),
                int(math.floor(east / self.cell_size)),
                int(math.floor(amsl / self.cell_size)))

    def add(self, points, now):
        '''points: [((lat, lon, amsl), colour)] seen at time now'''
        for (pos, colour) in points:
            self.cells[self._cell(*pos)] = (pos, colour, now)
        if len(self.cells) > self.max_points:
            # drop the oldest
            oldest = sorted(self.cells.items(), key=lambda kv: kv[1][2])
            for (key, _) in oldest[:len(self.cells) - self.max_points]:
                del self.cells[key]

    def points(self, now, persist_time):
        '''[((lat, lon, amsl), (r, g, b, alpha))], dropping expired points'''
        ret = []
        expired = []
        for (key, (pos, colour, seen)) in self.cells.items():
            age = now - seen
            if age >= persist_time:
                expired.append(key)
                continue
            alpha = 1.0 - max(0.0, age) / persist_time
            ret.append((pos, tuple(colour[:3]) + (alpha,)))
        for key in expired:
            del self.cells[key]
        return ret

    def clear(self):
        self.cells = {}
        self.origin = None


class PointCloudAssembler:
    '''join a scan split over several PointCloud messages'''
    def __init__(self):
        self.scans = {}

    def add(self, key, scan_id, index, count, points):
        '''returns the scan's points once every message has arrived'''
        if count == 0 or index >= count:
            return None
        scan = self.scans.get(key)
        if scan is None or scan['scan_id'] != scan_id or scan['count'] != count:
            scan = {'scan_id': scan_id, 'count': count, 'parts': {}}
            self.scans[key] = scan
        scan['parts'][index] = points
        if len(scan['parts']) != count:
            return None
        del self.scans[key]
        ret = []
        for i in range(count):
            ret.extend(scan['parts'][i])
        return ret


def zone_wedges(scan, mounting, pose):
    '''polygons for each zone of a SectorScan.  Returns
    [([(lat, lon, amsl), ...], target)], the first vertex being the
    sensor.  Clear zones are drawn out to the maximum range'''
    wedges = []
    origin = pose.body_to_world(0, 0, 0)
    for i, (target, range_m, _vel) in enumerate(scan.zones):
        if target == TARGET_NONE or not range_m > 0:
            target = TARGET_NONE
            range_m = scan.max_range_m
        start = scan.first_zone_start_deg + i * scan.zone_width_deg
        steps = max(1, int(math.ceil(abs(scan.zone_width_deg) / ZONE_ARC_STEP_DEG)))
        points = [origin]
        for s in range(steps + 1):
            a = math.radians(start + scan.zone_width_deg * s / steps)
            body = mounting.sensor_to_body(range_m * math.cos(a), range_m * math.sin(a), 0)
            points.append(pose.body_to_world(*body))
        wedges.append((points, target))
    return wedges


def cloud_points(cloud, mounting, pose):
    '''world positions of a PointCloud: [((lat, lon, amsl), target)]'''
    ret = []
    for (x, y, z, vel) in cloud.points:
        if any(math.isnan(v) for v in (x, y, z)):
            continue
        body = mounting.sensor_to_body(x, y, z)
        ret.append((pose.body_to_world(*body), velocity_target(vel)))
    return ret


def dsdl_dirs(root):
    '''the namespace directories below a DSDL checkout, except uavcan
    which pydronecan always loads itself'''
    if not root:
        return []
    root = os.path.expanduser(root)
    return [os.path.join(root, d) for d in sorted(os.listdir(root))
            if d != 'uavcan' and not d.startswith('.') and
            os.path.isdir(os.path.join(root, d))]


class Receiver:
    '''receive proximity scans on a CAN interface with pydronecan, in a
    background thread'''
    def __init__(self, device, dsdl_root=None, node_id=127):
        import dronecan
        self.dronecan = dronecan
        if not hasattr(dronecan, 'dronecan') or not hasattr(dronecan.dronecan.sensors, 'proximity'):
            dirs = dsdl_dirs(dsdl_root)
            if not dirs:
                raise RuntimeError("pydronecan does not know dronecan.sensors.proximity; "
                                   "set map3d dsdl to a DSDL checkout containing it")
            dronecan.load_dsdl(*dirs)
        self.node = dronecan.make_node(device, node_id=node_id)
        self.node.add_handler(dronecan.dronecan.sensors.proximity.SectorScan, self.handle_sector_scan)
        self.node.add_handler(dronecan.dronecan.sensors.proximity.PointCloud, self.handle_point_cloud)
        self.lock = threading.Lock()
        self.sector_scans = {}
        self.point_clouds = {}
        self.assembler = PointCloudAssembler()
        self.error = None
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while self.running:
            try:
                self.node.spin(0.1)
            except Exception as ex:
                # keep going through malformed transfers, but remember why
                self.error = str(ex)
        self.node.close()

    def handle_sector_scan(self, event):
        scan = SectorScan(event.message)
        with self.lock:
            self.sector_scans[(event.transfer.source_node_id, scan.sensor_id)] = scan

    def handle_point_cloud(self, event):
        m = event.message
        key = (event.transfer.source_node_id, m.sensor_id)
        points = [(p.x_m, p.y_m, p.z_m, p.radial_velocity_m_s) for p in m.points]
        with self.lock:
            complete = self.assembler.add(key, m.scan_id, m.message_index, m.message_count, points)
            if complete is not None:
                self.point_clouds[key] = PointCloud(m.sensor_id, complete)

    def latest(self):
        '''the latest non-stale SectorScan and PointCloud for each sensor'''
        now = time.time()
        with self.lock:
            scans = [s for s in self.sector_scans.values() if now - s.received < STALE_TIME]
            clouds = [c for c in self.point_clouds.values() if now - c.received < STALE_TIME]
        return (scans, clouds)

    def close(self):
        self.running = False
        self.thread.join(1.0)
