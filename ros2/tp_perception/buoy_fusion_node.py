#!/usr/bin/env python3
"""buoy_fusion_node.py — 카메라(색·방위) + 라이다(거리)로 탐색 부표 셋의 위치를 그 자리에서 찾는다

  입력   전방 카메라 image_raw · camera_info
         /tp/points_filtered   cloud_node 가 수평으로 돌리고 수면·자기 선체를 걷어 낸 점군 (라이다 좌표계)
         ground_truth_odometry 배 위치·선수각 (camera_node 와 같은 출처)
  출력   /tp/buoy/red · /tp/buoy/green · /tp/buoy/yellow   geometry_msgs/Vector3
             x, y = 그 색 부표 [북, 동] m,  z = 지금까지 짝지은 횟수
             아직 확정 못 한 색은 [0, 0] (탐색 구역 밖의 값이라 Simulink 가 "모름" 으로 읽는다)

  방식
    1) 라이다 점군을 0.4 m 격자로 묶어 덩어리를 만든다. 지름 2.5 m 를 넘는 덩어리(도크 벽 등)는 버린다.
    2) 카메라에서 빨강·초록·노랑 덩어리를 찾아 방위를 잰다.
    3) 카메라 원점에서 본 방위가 3 deg 안으로 같고, 화면 높이가 거리와 맞는 라이다 덩어리를 짝짓는다.
    4) 배 위치로 북·동 좌표를 내고, setup.m 의 SEARCH_AREA 밖이면 버린다 (게이트·경계 부표 오인 방지).
    5) 색마다 최근 값의 중앙값을 위치로 쓴다. 5 번 넘게 보면 확정.
    6) 확정된 부표 근처 2 m 안의 라이다 덩어리는 색이 안 보여도(선회 중 옆에 있을 때) 그 부표로 보고 갱신한다.

  판단·제어는 하지 않는다. "무엇이 어디에 보이는가" 만 낸다 (요구조건 4-C2).
"""
import collections
import math
import os
import re

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

from percep_common import CAM_IMAGE, CAM_INFO, OUT_QOS, SENSOR_QOS, find_blobs

COLORS = ('red', 'green', 'yellow')
LIDAR_X = 0.7          # 라이다가 base_link 앞쪽으로 떨어진 거리 [m] (sim/wamv_term_components.xacro)
CAM_X = 1.0            # 카메라가 base_link 앞쪽으로 떨어진 거리 [m]
BUOY_H = 2.0           # 탐색 부표(원기둥) 높이 [m] — 화면 높이와 거리의 짝 검사에 쓴다


def read_setup(path):
    """setup.m 에서 NAME = [ ... ]; 꼴 행렬을 읽는다 (viz_node.py 와 같은 방식)."""
    txt = open(path, encoding='utf-8').read()
    out = {}
    for m in re.finditer(r'^([A-Z][A-Z0-9_]*)\s*=\s*\[(.*?)\];', txt, re.S | re.M):
        body = '\n'.join(l.split('%')[0] for l in m.group(2).split('\n'))
        rows = [r for r in re.split(r'[;\n]', body) if r.strip()]
        try:
            out[m.group(1)] = [[float(v) for v in r.replace(',', ' ').split()] for r in rows]
        except ValueError:
            pass
    return out


def clusters_2d(xy, cell=0.4, max_size=2.5, min_pts=3):
    """점 (N,2) → 덩어리 중심 목록 [(x, y, 크기, 점 수)]. 격자 칸을 8 방향으로 이어 묶는다."""
    if len(xy) == 0:
        return []
    ij = np.floor(xy / cell).astype(np.int64)
    cells = {}
    for k, key in enumerate(map(tuple, ij)):
        cells.setdefault(key, []).append(k)
    seen = set()
    out = []
    for start in cells:
        if start in seen:
            continue
        stack = [start]
        seen.add(start)
        idx = []
        while stack:
            c = stack.pop()
            idx.extend(cells[c])
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    n = (c[0] + di, c[1] + dj)
                    if n in cells and n not in seen:
                        seen.add(n)
                        stack.append(n)
        if len(idx) < min_pts:
            continue
        p = xy[idx]
        size = float(np.max(np.ptp(p, axis=0)))
        if size > max_size:
            continue
        c = p.mean(axis=0)
        out.append((float(c[0]), float(c[1]), size, len(idx)))
    return out


class BuoyFusion(Node):
    def __init__(self):
        super().__init__('tp_buoy_fusion')
        p = self.declare_parameter
        here = os.path.dirname(os.path.abspath(__file__))
        cfg = read_setup(os.path.join(here, '..', '..', 'setup.m'))
        area = cfg.get('SEARCH_AREA', [[0.0, 34.0, -64.0, -22.0]])[0]
        self.area = area                                      # [북최소 북최대 동최소 동최대]
        self.tol = math.radians(p('match_deg', 3.0).value)
        self.min_area = p('min_area', 40).value               # 30 m 앞 부표 ≈ 300 px
        self.r_rng = p('range', [2.0, 35.0]).value
        self.n_confirm = p('n_confirm', 5).value
        self.track_r = p('track_radius', 2.0).value
        self.win = p('window', 60).value
        self.bridge = CvBridge()
        self.fx = None
        self.cx = 320.0
        self.pose = None                                      # 월드 ENU (x 동, y 북, yaw)
        self.cl = []                                          # 최근 라이다 덩어리 (base_link 좌표)
        self.hits = {c: collections.deque(maxlen=self.win) for c in COLORS}
        self.est = {c: None for c in COLORS}
        self.pub = {c: self.create_publisher(Vector3, '/tp/buoy/' + c, OUT_QOS) for c in COLORS}
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Image, CAM_IMAGE, self.on_image, SENSOR_QOS)
        self.create_subscription(PointCloud2, '/tp/points_filtered', self.on_cloud, SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry',
                                 self.on_odom, SENSOR_QOS)
        self.create_timer(0.1, self.publish)
        self.n_img = 0
        self.get_logger().info('탐색 구역 북 %.0f..%.0f 동 %.0f..%.0f' % tuple(area))

    # ------------------------------------------------------------------ 입력
    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def on_cloud(self, m):
        rec = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(rec) == 0:
            self.cl = []
            return
        xy = np.stack([rec['x'], rec['y']], axis=-1).astype(np.float64)
        xy[:, 0] += LIDAR_X                                   # 라이다 → base_link
        self.cl = clusters_2d(xy)
        self.track_lidar_only()

    # ------------------------------------------------------------------ 좌표
    def to_ne(self, xb, yb):
        """base_link (x 앞, y 좌현) → [북, 동]"""
        x, y, yaw = self.pose
        X = x + xb * math.cos(yaw) - yb * math.sin(yaw)
        Y = y + xb * math.sin(yaw) + yb * math.cos(yaw)
        return Y, X

    def in_area(self, n, e):
        a = self.area
        return a[0] <= n <= a[1] and a[2] <= e <= a[3]

    def add_hit(self, c, n, e):
        self.hits[c].append((n, e))
        if len(self.hits[c]) >= self.n_confirm:
            h = np.array(self.hits[c])
            self.est[c] = (float(np.median(h[:, 0])), float(np.median(h[:, 1])))

    # ------------------------------------------------------------------ 퓨전
    def on_image(self, m):
        if self.fx is None or self.pose is None or not self.cl:
            return
        img = self.bridge.imgmsg_to_cv2(m, 'bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        # 라이다 덩어리를 카메라 원점에서 본 방위 (좌현 +) · 거리
        cl = [(math.atan2(y, x - CAM_X), math.hypot(x - CAM_X, y), x, y) for x, y, _, _ in self.cl
              if x - CAM_X > 0.5]
        if not cl:
            return
        for c in COLORS:
            for b in find_blobs(hsv, c, self.min_area, 3):
                a = -math.atan2(b['u'] - self.cx, self.fx)    # 화면 오른쪽 + → 좌현 + 로 뒤집음
                best = None
                for brg, r, x, y in cl:
                    if not (self.r_rng[0] < r < self.r_rng[1]):
                        continue
                    d = abs(math.atan2(math.sin(brg - a), math.cos(brg - a)))
                    if d > self.tol:
                        continue
                    h_exp = self.fx * BUOY_H / r                # 이 거리에서 부표가 차지할 화면 높이 [px]
                    if not (0.35 * h_exp < b['h'] < 2.5 * h_exp):
                        continue
                    if best is None or d < best[0]:
                        best = (d, x, y)
                if best is None:
                    continue
                n, e = self.to_ne(best[1], best[2])
                if self.in_area(n, e):
                    self.add_hit(c, n, e)
        self.n_img += 1
        if self.n_img % 50 == 1:
            self.log_state()

    def track_lidar_only(self):
        """확정된 부표 근처의 덩어리는 색이 안 보여도 그 부표로 보고 갱신 (선회 중 옆에 있을 때)."""
        if self.pose is None:
            return
        for c in COLORS:
            if self.est[c] is None:
                continue
            en, ee = self.est[c]
            best = None
            for x, y, _, _ in self.cl:
                n, e = self.to_ne(x, y)
                d = math.hypot(n - en, e - ee)
                if d < self.track_r and (best is None or d < best[0]):
                    best = (d, n, e)
            if best is not None:
                self.add_hit(c, best[1], best[2])

    # ------------------------------------------------------------------ 출력
    def publish(self):
        for c in COLORS:
            n, e = self.est[c] if self.est[c] is not None else (0.0, 0.0)
            self.pub[c].publish(Vector3(x=float(n), y=float(e), z=float(len(self.hits[c]))))

    def log_state(self):
        s = ', '.join('%s %s(%d)' % (c, '(%.1f, %.1f)' % self.est[c] if self.est[c] else '-',
                                     len(self.hits[c])) for c in COLORS)
        self.get_logger().info('부표 추정 [북, 동]: ' + s)


def main():
    rclpy.init()
    rclpy.spin(BuoyFusion())


if __name__ == '__main__':
    main()
