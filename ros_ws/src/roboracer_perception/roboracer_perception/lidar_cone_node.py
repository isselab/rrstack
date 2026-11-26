# SPDX-License-Identifier: MIT
# Authors: Sai Tarun Bhyri
# Copyright (c) 2026 AVAI Team, Chair of Software Engineering, Ruhr University Bochum
#
# LiDAR cone detection with left/right chaining (no YOLO).
#
#   /scan --> clusters --> cone-sized clusters --> left / right chains
#                                                     ^ colour check (camera image + depth)
#   --> /cones/left, /cones/right  (PoseArray, base_link, scan stamp)
#
# The chains are virtual track boundaries. delaunay_node plans on them exactly
# as on blue/yellow camera cones (left = blue_topic, right = yellow_topic).
#
# Why this works (tested offline in Gazebo, 535 known poses):
#   - The LiDAR sees ~270 deg, including cones BESIDE the car. Beside the car the
#     sign of y is unambiguous (left/right), so rows start there.
#   - Rows grow forward from cone to cone. Only a LONG link (one cone missing)
#     can jump to the other row, so a long link needs the camera's colour to agree.
#   - Processing ~1.4 ms per scan; the colour check ~0.1 ms (no neural network).
#   - The colour check is decided live: image and depth must be within colour_max_age
#     of the scan, otherwise "no colour" (a stuck camera never confirms an old scene).
#   - Without colour (camera off, old or missing) there are no long links, and short
#     links get strict: link <= track_width - strict_margin, the cone keeps ~1 track
#     width from the other row and must not fit the other row's next position better.
#     If no cone passes, the row stops there (shorter row, never a wrong one).
#
# Visualisation (publish_markers: true):
#   /lidar_cones/markers      all cone clusters (grey), left chain (blue line), right
#                             chain (yellow line), seeds (big spheres), long links
#                             (orange), colour checks (blue/yellow = confirmed,
#                             red = unknown or wrong colour -> long link refused)
#   /lidar_cones/debug_image  camera image with every LiDAR cone projected onto it:
#                             circle in its chain colour (grey = in no chain), a filled
#                             dot where the colour check ran, a cross = depth mismatch

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseArray
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

BLUE = (0.1, 0.35, 1.0)
YELLOW = (1.0, 0.85, 0.0)
GREY = (0.6, 0.6, 0.6)
ORANGE = (1.0, 0.5, 0.0)
RED = (1.0, 0.1, 0.1)


def angle_between(u, v):
    nu, nv = math.hypot(*u), math.hypot(*v)
    if nu < 1e-9 or nv < 1e-9:
        return 0.0
    c = (u[0] * v[0] + u[1] * v[1]) / (nu * nv)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def rotate(v, a):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


class LidarConeNode(Node):

    def __init__(self):
        super().__init__('lidar_cone_node')
        names = []

        def d(name, default):
            names.append(name)
            self.declare_parameter(name, default)
        d('scan_topic', '/scan')
        d('left_topic', '/cones/left')
        d('right_topic', '/cones/right')
        d('frame', 'base_link')
        d('laser_x', 0.37)              # LiDAR ahead of base_link [m]
        d('max_range', 3.5)             # ignore clusters further away [m]
        d('cluster_jump', 0.15)         # new cluster when neighbouring points are further apart [m]
        # cone size at scan height: a parameter, defaults = Gazebo cones world
        d('cone_min_width', 0.02)
        d('cone_max_width', 0.15)
        d('cone_radius', 0.05)          # cluster surface -> cone centre [m]
        d('min_points', 2)
        d('points_ratio_min', 0.4)      # measured / expected beams for that width and range
        d('points_ratio_max', 2.5)
        # chaining
        d('seed_x', 0.6)                # seed = cone directly beside the car, |x| <= this [m]
        d('track_width', 1.35)          # seed a missing side this far across [m]
        d('across_tol', 0.5)
        d('normal_link', 1.1)           # max normal link (cone spacing ~0.8 m) [m]
        d('turn_max_deg', 60.0)         # max bend of a row between two links
        d('pred_tol', 0.35)             # long link: distance to the predicted position [m]
        d('track_min', 0.8)             # a row never comes closer than this to the other row [m]
        # colour check (long links only)
        d('colour_check', True)         # off = LiDAR only: long links are never made
        d('colour_max_age', 0.3)        # image + depth must be this fresh vs the scan [s]
        # strict short links, used only while there is NO fresh colour (camera off / old / missing):
        d('strict_margin', 0.25)        # link <= track_width - this (the other row is ~1 track width away)
        d('strict_width_tol', 0.3)      # new cone >= track_width - this from the other row
        d('image_topic', '/camera/color/image_raw')
        d('depth_topic', '/camera/depth/image_raw')
        d('camera_info_topic', '/camera/color/camera_info')
        d('camera_x', 0.37)             # camera optical centre in base_link [m]
        d('camera_z', 0.125)
        d('sample_z', [0.04, 0.08, 0.12])   # heights on the cone body to sample [m]
        d('patch', 3)                   # half size of a sampled pixel patch
        d('depth_tol', 0.15)            # depth at the pixel vs expected distance [m]
        d('hsv_blue_low', [95, 80, 40])
        d('hsv_blue_high', [135, 255, 255])
        d('hsv_yellow_low', [18, 80, 60])
        d('hsv_yellow_high', [40, 255, 255])
        # visualisation
        d('publish_markers', True)
        d('marker_topic', '/lidar_cones/markers')
        d('debug_image_topic', '/lidar_cones/debug_image')
        d('debug_image_rate', 5.0)      # [Hz], the image is heavier than the markers

        self.p = {n: self.get_parameter(n).value for n in names}
        p = self.p
        self.bridge = CvBridge()
        self.K = None
        self.hsv = None
        self.bgr = None
        self.depth = None
        self.img_t = None                # header stamps [s] of the last image / depth
        self.depth_t = None
        self.scan_t = None
        self.dbg = None                  # per-scan debug info for the visualisers
        self._last_image_pub = 0.0
        self.stats = {'scans': 0, 'long_links': 0, 'long_rejected': 0, 'colour_stale': 0,
                      'strict_scans': 0, 'strict_refused': 0}
        self.strict = False              # this scan: no fresh colour -> strict short links

        self.left_pub = self.create_publisher(PoseArray, p['left_topic'], 5)
        self.right_pub = self.create_publisher(PoseArray, p['right_topic'], 5)
        self.create_subscription(LaserScan, p['scan_topic'], self.scan_cb, 5)
        if p['publish_markers']:
            self.marker_pub = self.create_publisher(MarkerArray, p['marker_topic'], 5)
            self.image_pub = self.create_publisher(Image, p['debug_image_topic'], 2)
        if p['colour_check'] or p['publish_markers']:
            self.create_subscription(Image, p['image_topic'], self.image_cb, 2)
            self.create_subscription(Image, p['depth_topic'], self.depth_cb, 2)
            self.create_subscription(CameraInfo, p['camera_info_topic'], self.info_cb, 2)
        self.create_timer(10.0, self._log_stats)
        self.get_logger().info(
            f'lidar_cone_node: cones {p["cone_min_width"]}-{p["cone_max_width"]} m wide, '
            f'range <= {p["max_range"]} m, colour check {"on" if p["colour_check"] else "off"}')

    # ------------------------------------------------------------ camera inputs
    def _log_stats(self):
        self.get_logger().info(f'stats {self.stats}')
        if self.p['colour_check']:
            missing = [t for t, v in (('image_topic', self.hsv), ('depth_topic', self.depth),
                                      ('camera_info_topic', self.K)) if v is None]
            if missing:   # colour check cannot run: every long link is refused (LiDAR only)
                self.get_logger().warn('colour check has no data from ' + ', '.join(
                    f"{self.p[t]}" for t in missing) + ': long links are refused')
            elif not self._colour_fresh():
                self.get_logger().warn(
                    f'camera data is old (image {self.scan_t - self.img_t:+.2f} s, depth '
                    f'{self.scan_t - self.depth_t:+.2f} s behind the scan): long links are refused')

    def info_cb(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    @staticmethod
    def _sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def _colour_fresh(self):
        """Image and depth both within colour_max_age of the current scan (checked live)."""
        if None in (self.scan_t, self.img_t, self.depth_t):
            return False
        a = self.p['colour_max_age']
        return abs(self.scan_t - self.img_t) <= a and abs(self.scan_t - self.depth_t) <= a

    def image_cb(self, msg):
        self.img_t = self._sec(msg.header.stamp)
        self.bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.hsv = cv2.cvtColor(self.bgr, cv2.COLOR_BGR2HSV)

    def depth_cb(self, msg):
        self.depth_t = self._sec(msg.header.stamp)
        if msg.encoding == '16UC1':       # RealSense: millimetres
            self.depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough').astype(np.float32) * 0.001
        else:                             # Gazebo: 32FC1 metres
            self.depth = self.bridge.imgmsg_to_cv2(msg, '32FC1')

    # ------------------------------------------------------------ main
    def scan_cb(self, scan):
        self.scan_t = self._sec(scan.header.stamp)
        self.stats['scans'] += 1
        self.dbg = {'seeds': [], 'long': [], 'checks': []}
        cones = self.find_cones(scan)
        left, right = self.chain(cones)
        for pts, pub in ((left, self.left_pub), (right, self.right_pub)):
            msg = PoseArray()
            msg.header.stamp = scan.header.stamp     # same stamp on both: delaunay pairs them
            msg.header.frame_id = self.p['frame']
            for x, y in pts:
                pose = Pose()
                pose.position.x, pose.position.y = float(x), float(y)
                pose.orientation.w = 1.0
                msg.poses.append(pose)
            pub.publish(msg)
        if self.p['publish_markers']:
            self.publish_markers(scan.header.stamp, cones, left, right)
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_image_pub >= 1.0 / self.p['debug_image_rate']:
                self._last_image_pub = now
                self.publish_debug_image(scan.header, cones, left, right)

    def find_cones(self, scan):
        """Scan -> cone centres in base_link.

        Cluster: neighbouring beams belong together unless the points are more
        than cluster_jump apart. Cone test (geometry only, no model):
          - width at scan height within cone_min_width..cone_max_width
          - number of beams fits that width at that range (rejects thin/sparse noise)
        """
        p = self.p
        lx = p['laser_x']
        pts = []
        for k, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < scan.range_min or r > p['max_range'] + 0.5:
                pts.append(None)
                continue
            a = scan.angle_min + k * scan.angle_increment
            pts.append((lx + r * math.cos(a), r * math.sin(a), r))
        groups, cur = [], []
        for q in pts + [None]:
            if q is not None and cur and math.dist(q[:2], cur[-1][:2]) <= p['cluster_jump']:
                cur.append(q)
                continue
            if cur:
                groups.append(cur)
            cur = [q] if q is not None else []
        cones = []
        for g in groups:
            r_mean = sum(q[2] for q in g) / len(g)
            if r_mean > p['max_range'] or len(g) < p['min_points']:
                continue
            w = math.dist(g[0][:2], g[-1][:2])
            expected = w / max(r_mean * scan.angle_increment, 1e-6) + 1.0
            ratio = len(g) / expected
            if not (p['cone_min_width'] <= w <= p['cone_max_width']):
                continue
            if not (p['points_ratio_min'] <= ratio <= p['points_ratio_max']):
                continue
            mx = sum(q[0] for q in g) / len(g)
            my = sum(q[1] for q in g) / len(g)
            a = math.atan2(my, mx - lx)        # the LiDAR sees the near surface: push back
            cones.append((mx + p['cone_radius'] * math.cos(a), my + p['cone_radius'] * math.sin(a)))
        return cones

    # ------------------------------------------------------------ chaining
    def colour_ok(self):
        """Can the colour check run on this scan? (switched on, data present and fresh)"""
        return (self.p['colour_check'] and self.K is not None and self.hsv is not None
                and self.depth is not None and self._colour_fresh())

    def chain(self, cones):
        """Left / right rows (ordered from the car forward)."""
        p = self.p
        # Without colour nothing can confirm a doubtful link: short links get strict too.
        self.strict = not self.colour_ok()
        if self.strict:
            self.stats['strict_scans'] += 1
        # Seeds: the cone directly beside the car on each side. There y > 0 is
        # always left, even with the car offset or turned (unlike cones ahead).
        seeds = {}
        for side in ('L', 'R'):
            beside = [i for i, (x, y) in enumerate(cones)
                      if abs(x) <= p['seed_x'] and (y > 0) == (side == 'L') and abs(y) < 2.0]
            seeds[side] = min(beside, key=lambda i: abs(cones[i][1])) if beside else None
        # R8 - cones beside the car missing on one side: take the cone one track
        # width across from the other side's seed.
        for side, other in (('L', 'R'), ('R', 'L')):
            if seeds[side] is None and seeds[other] is not None:
                ox, oy = cones[seeds[other]]
                target = (ox, oy + (p['track_width'] if side == 'L' else -p['track_width']))
                cand = [i for i in range(len(cones)) if i != seeds[other]
                        and math.dist(cones[i], target) <= p['across_tol']]
                if cand:
                    seeds[side] = min(cand, key=lambda i: math.dist(cones[i], target))

        rows, used = {}, set()
        for side in ('L', 'R'):
            if seeds[side] is not None:
                rows[side] = {'idx': [seeds[side]], 'dir': None, 'turn': 0.0, 'step': None}
                used.add(seeds[side])
                self.dbg['seeds'].append((cones[seeds[side]], side))

        grown = True
        while grown:
            grown = False
            for side in ('L', 'R'):
                if side in rows and self._grow(cones, rows, side, used):
                    grown = True
        return ([cones[i] for i in rows['L']['idx']] if 'L' in rows else [],
                [cones[i] for i in rows['R']['idx']] if 'R' in rows else [])

    def _allowed(self, cones, rows, side, i):
        """A row never crosses or touches the other row."""
        other = rows.get('R' if side == 'L' else 'L')
        if not other:
            return True
        c = cones[i]
        if min(math.dist(c, cones[j]) for j in other['idx']) < self.p['track_min']:
            return False
        if other['dir'] is not None:
            o = cones[other['idx'][-1]]
            od = other['dir']
            cross = od[0] * (c[1] - o[1]) - od[1] * (c[0] - o[0])
            if (side == 'L' and cross < 0) or (side == 'R' and cross > 0):
                return False
        return True

    @staticmethod
    def _predict(cones, row):
        """Where the row's next cone should be (same step, same bend), or None."""
        if row['dir'] is None:
            return None
        last = cones[row['idx'][-1]]
        d1 = rotate(row['dir'], row['turn'])
        return (last[0] + d1[0] * row['step'], last[1] + d1[1] * row['step'])

    def _strict_ok(self, cones, rows, side, i, own_pred):
        """No colour: a short link must clearly belong to this row, else the row stops.
          - the cone is not a better fit for the OTHER row's next position (no stealing)
          - it keeps about one track width from the other row"""
        p = self.p
        other = rows.get('R' if side == 'L' else 'L')
        if not other:
            return True
        c = cones[i]
        if min(math.dist(c, cones[j]) for j in other['idx']) < p['track_width'] - p['strict_width_tol']:
            return False
        o_pred = self._predict(cones, other)
        if o_pred is not None and own_pred is not None and math.dist(c, o_pred) < math.dist(c, own_pred):
            return False
        return True

    def _grow(self, cones, rows, side, used):
        p = self.p
        row = rows[side]
        last = cones[row['idx'][-1]]
        free = [i for i in range(len(cones)) if i not in used and self._allowed(cones, rows, side, i)]
        link_max = p['normal_link']
        if self.strict:
            link_max = min(link_max, p['track_width'] - p['strict_margin'])
        pick, is_long = None, False
        if row['dir'] is None:
            # first link: nearest cone forward of the seed
            cand = [i for i in free if cones[i][0] - last[0] > 0.1
                    and 0.2 <= math.dist(cones[i], last) <= link_max]
            if self.strict:
                kept = [i for i in cand if self._strict_ok(cones, rows, side, i, None)]
                self.stats['strict_refused'] += len(cand) - len(kept)
                cand = kept
            if cand:
                pick = min(cand, key=lambda i: math.dist(cones[i], last))
        else:
            d1 = rotate(row['dir'], row['turn'])
            pred = (last[0] + d1[0] * row['step'], last[1] + d1[1] * row['step'])
            # normal link: next cone at normal spacing within the turn limit
            cand = [i for i in free if 0.2 <= math.dist(cones[i], last) <= link_max
                    and angle_between(row['dir'], (cones[i][0] - last[0], cones[i][1] - last[1]))
                    <= p['turn_max_deg']]
            if self.strict:
                kept = [i for i in cand if self._strict_ok(cones, rows, side, i, pred)]
                self.stats['strict_refused'] += len(cand) - len(kept)
                cand = kept
            if cand:
                pick = min(cand, key=lambda i: math.dist(cones[i], pred))
            elif not self.strict:
                # Long link (one cone missing), only with a fresh camera colour.
                # A 1.6 m gap is longer than the distance to the other row (~1.2-1.5 m), so in a curve the nearest
                # cone may belong to the other row. Accept only a cone at the
                # predicted position two steps ahead AND with the right colour.
                d2 = rotate(d1, row['turn'])
                pred2 = (pred[0] + d2[0] * row['step'], pred[1] + d2[1] * row['step'])
                cand = [i for i in free if math.dist(cones[i], pred2) <= p['pred_tol'] * 1.2]
                if cand:
                    j = min(cand, key=lambda i: math.dist(cones[i], pred2))
                    got = self.colour_of(cones[j])
                    self.dbg['checks'].append((cones[j], got, got == side))
                    if got == side:
                        pick, is_long = j, True
                        self.stats['long_links'] += 1
                        self.dbg['long'].append((last, cones[j]))
                    else:
                        self.stats['long_rejected'] += 1
        if pick is None:
            return False
        v = (cones[pick][0] - last[0], cones[pick][1] - last[1])
        dist = math.hypot(*v)
        new_dir = (v[0] / dist, v[1] / dist)
        if row['dir'] is not None:
            a = math.atan2(row['dir'][0] * new_dir[1] - row['dir'][1] * new_dir[0],
                           row['dir'][0] * new_dir[0] + row['dir'][1] * new_dir[1])
            row['turn'] = a / (2.0 if is_long else 1.0)
        row['dir'] = rotate(new_dir, row['turn'] / 2.0) if is_long else new_dir
        row['step'] = dist / (2.0 if is_long else 1.0)
        row['idx'].append(pick)
        used.add(pick)
        return True

    # ------------------------------------------------------------ colour check
    def colour_of(self, cone):
        """'L' (blue), 'R' (yellow) or None (outside the image, occluded, unclear).

        Project the LiDAR cone into the camera image, check the depth there
        matches (same object, not hidden behind another), read the pixel colour.
        No YOLO: the LiDAR already says where to look.
        """
        p = self.p
        if not p['colour_check'] or self.K is None or self.hsv is None or self.depth is None:
            return None
        if not self._colour_fresh():     # an old image may show a different scene
            self.stats['colour_stale'] += 1
            return None
        fx, fy, cx, cy, W, H = self.K
        X, Y = cone
        zc = X - p['camera_x']
        if zc < 0.2:
            return None
        h = int(p['patch'])
        votes = {'L': 0, 'R': 0}
        for Z in p['sample_z']:
            u = int(round(fx * (-Y) / zc + cx))
            v = int(round(fy * (-(Z - p['camera_z'])) / zc + cy))
            if not (h <= u < W - h and h <= v < H - h):
                continue
            d = self.depth[v - h:v + h + 1, u - h:u + h + 1]
            d = d[np.isfinite(d) & (d > 0)]
            if d.size == 0 or abs(float(np.median(d)) - (zc - p['cone_radius'])) > p['depth_tol']:
                continue
            patch = self.hsv[v - h:v + h + 1, u - h:u + h + 1]
            for side, lo, hi in (('L', 'hsv_blue_low', 'hsv_blue_high'),
                                 ('R', 'hsv_yellow_low', 'hsv_yellow_high')):
                votes[side] += int(cv2.inRange(patch, np.array(p[lo]), np.array(p[hi])).sum() // 255)
        if max(votes.values()) < (2 * h + 1) ** 2:
            return None
        return max(votes, key=votes.get)


    # ------------------------------------------------------------ visualisation
    def _marker(self, stamp, ns, mid, mtype, scale, rgb, alpha=1.0):
        m = Marker()
        m.header.frame_id = self.p['frame']
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = scale
        m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=alpha)
        m.pose.orientation.w = 1.0
        return m

    def _points(self, m, pts, z=0.0):
        for x, y in pts:
            m.points.append(Point(x=float(x), y=float(y), z=z))
        if not m.points:
            m.action = Marker.DELETE      # RViz complains about empty point lists
        return m

    def publish_markers(self, stamp, cones, left, right):
        S, L = Marker.SPHERE_LIST, Marker.LINE_STRIP
        arr = MarkerArray()
        arr.markers.append(self._points(self._marker(stamp, 'clusters', 0, S, 0.08, GREY), cones))
        arr.markers.append(self._points(self._marker(stamp, 'left_chain', 1, L, 0.03, BLUE), left, 0.02))
        arr.markers.append(self._points(self._marker(stamp, 'right_chain', 2, L, 0.03, YELLOW), right, 0.02))
        seeds = self._marker(stamp, 'seeds', 3, S, 0.22, (1.0, 1.0, 1.0), 0.6)
        for c, side in self.dbg['seeds']:
            seeds.points.append(Point(x=float(c[0]), y=float(c[1]), z=0.0))
            rgb = BLUE if side == 'L' else YELLOW
            seeds.colors.append(ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.6))
        if not seeds.points:
            seeds.action = Marker.DELETE
        arr.markers.append(seeds)
        longs = self._marker(stamp, 'long_links', 4, Marker.LINE_LIST, 0.05, ORANGE)
        arr.markers.append(self._points(longs, [p for seg in self.dbg['long'] for p in seg], 0.03))
        checks = self._marker(stamp, 'colour_checks', 5, S, 0.2, (1.0, 1.0, 1.0), 0.5)
        for c, got, accepted in self.dbg['checks']:
            checks.points.append(Point(x=float(c[0]), y=float(c[1]), z=0.15))
            rgb = (BLUE if got == 'L' else YELLOW) if accepted else RED
            checks.colors.append(ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.5))
        if not checks.points:
            checks.action = Marker.DELETE
        arr.markers.append(checks)
        txt = self._marker(stamp, 'readout', 6, Marker.TEXT_VIEW_FACING, 0.15, (1.0, 1.0, 1.0))
        txt.pose.position.z = 1.0
        txt.text = (f'clusters={len(cones)} left={len(left)} right={len(right)}\n'
                    f'long links={len(self.dbg["long"])} '
                    f'refused={sum(1 for c in self.dbg["checks"] if not c[2])}')
        arr.markers.append(txt)
        self.marker_pub.publish(arr)

    def _project(self, x, y, z):
        fx, fy, cx, cy, W, H = self.K
        zc = x - self.p['camera_x']
        if zc < 0.2:
            return None
        u = int(round(fx * (-y) / zc + cx))
        v = int(round(fy * (-(z - self.p['camera_z'])) / zc + cy))
        return (u, v) if 0 <= u < W and 0 <= v < H else None

    def publish_debug_image(self, header, cones, left, right):
        if self.bgr is None or self.K is None:
            return
        img = self.bgr.copy()
        bgr = {'L': (255, 90, 25), 'R': (0, 215, 255), None: (160, 160, 160)}
        side_of = {c: 'L' for c in left}
        side_of.update({c: 'R' for c in right})
        mid_z = self.p['sample_z'][len(self.p['sample_z']) // 2]
        for c in cones:
            uv = self._project(c[0], c[1], mid_z)
            if uv is None:
                continue
            zc = c[0] - self.p['camera_x']
            r = max(4, int(self.K[0] * 0.08 / zc))           # ~cone width in pixels
            cv2.circle(img, uv, r, bgr[side_of.get(c)], 2)
            if self.depth is not None:
                d = self.depth[uv[1], uv[0]]
                if not (np.isfinite(d) and abs(float(d) - (zc - self.p['cone_radius'])) <= self.p['depth_tol']):
                    cv2.drawMarker(img, uv, (0, 0, 255), cv2.MARKER_TILTED_CROSS, r, 2)
        for c, got, accepted in self.dbg['checks']:
            uv = self._project(c[0], c[1], mid_z)
            if uv is not None:
                cv2.circle(img, uv, 5, bgr[got] if accepted else (0, 0, 255), -1)
        cv2.putText(img, f'left {len(left)}  right {len(right)}  long {len(self.dbg["long"])}',
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = header
        out.header.frame_id = 'camera_color_optical_frame'
        self.image_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarConeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
