#!/usr/bin/env python3
"""camera_node.py — 전방 카메라 한 대로 게이트 · 탐색 부표 · 도킹 표식을 본다

  입력   /wamv/sensors/cameras/front_camera_sensor/image_raw, camera_info
  출력   (모두 판단·제어 없이 '무엇이 어디에 보이는가' 만 낸다 — 요구조건 4-C2)
    /tp/gate     geometry_msgs/Vector3   x = 1 쌍을 찾음 / 0 못 찾음
                                         y = 게이트 중심 상대방위 [deg] (우현 +)
                                         z = 두 부표 사이 화면 거리 [px] (가까울수록 큼)
    /tp/search   geometry_msgs/Vector3   x = 색 번호 (0 없음 · 1 빨강 · 2 초록 · 5 노랑)
                                         y = 상대방위 [deg]   z = 면적 [px]
    /tp/placard  geometry_msgs/Twist     linear  = 서 · 가운데 · 동 베이 표식의 색 번호
                                         angular = 같은 차례의 모양 번호 (1 삼각 · 2 원 · 3 네모)
                                         0 = 아직 모름. 최근 N 장의 다수결로 낸다
    /tp/camera_debug  sensor_msgs/Image  탐지 결과를 얹은 영상 (Rviz2 · 녹화용)

  표식 칸 나누기 — 배가 표식을 보는 자리(setup.m DOCK_LOOK, 북향)에 서 있을 때
    베이 중심 동 -8.6 · 0 · +8.6 이 약 -32 · 0 · +32 deg 로 보인다. 방위 ±16 deg 를 경계로 가른다.
"""
import collections
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from percep_common import (CAM_IMAGE, CAM_INFO, COLOR_ID, DRAW_BGR, OUT_QOS, SENSOR_QOS,
                           bearing_deg, find_blobs, shape_of)

SHAPE_TXT = {0: '?', 1: 'TRI', 2: 'CIR', 3: 'SQR'}


class CameraNode(Node):
    def __init__(self):
        super().__init__('tp_camera')
        p = self.declare_parameter
        self.gate_min_area = p('gate_min_area', 80).value
        self.search_min_area = p('search_min_area', 500).value   # 11 m 앞 탐색 부표 ≈ 2000 px. 먼 물체를 버린다
        self.search_max_brg = p('search_max_brg', 30.0).value
        self.pl_band = p('placard_band', [0.18, 0.47]).value     # 화면 높이 비율 (하늘 · 도크 벽 제외)
        self.pl_area = p('placard_area', [25, 3000]).value
        self.pl_split = p('placard_split_deg', 16.0).value     # 자세를 모를 때만 쓰는 화면 방위 경계
        #  표식 자리 (월드 ENU x 동, y 북) — 베이 중심 동 -8.6 · 0 · +8.6, 뒷벽 앞 북 29.6
        self.pl_xy = [(-8.6, 29.6), (0.0, 29.6), (8.6, 29.6)]
        self.pl_gate_deg = p('placard_assign_deg', 7.0).value   # 예상 방위와 이보다 어긋나면 버린다
        self.pl_max_range = p('placard_max_range', 22.0).value  # 이보다 멀면 모양이 흔들려 투표하지 않는다
        self.pose = None
        self.pl_window = p('placard_window', 40).value
        self.pl_min_votes = p('placard_min_votes', 10).value
        self.bridge = CvBridge()
        self.fx = None
        self.cx = 320.0
        self.votes = [collections.deque(maxlen=self.pl_window) for _ in range(3)]
        self.pub_gate = self.create_publisher(Vector3, '/tp/gate', OUT_QOS)
        self.pub_search = self.create_publisher(Vector3, '/tp/search', OUT_QOS)
        self.pub_pl = self.create_publisher(Twist, '/tp/placard', OUT_QOS)
        self.pub_dbg = self.create_publisher(Image, '/tp/camera_debug', SENSOR_QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Image, CAM_IMAGE, self.on_image, SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry',
                                 self.on_odom, SENSOR_QOS)
        self.n = 0

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        #  카메라는 선체 앞 1.0 m
        x = m.pose.pose.position.x + 1.0 * math.cos(yaw)
        y = m.pose.pose.position.y + 1.0 * math.sin(yaw)
        self.pose = (x, y, yaw)

    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    # ------------------------------------------------------------------ 게이트
    def gate(self, hsv, img_area):
        big = 0.25 * img_area                  # 6 m 앞 부표가 화면의 5 % 를 차지한다 (출발선 실측)
        red = [b for b in find_blobs(hsv, 'red', self.gate_min_area, 4) if b['area'] < big]
        grn = [b for b in find_blobs(hsv, 'green', self.gate_min_area, 4) if b['area'] < big]
        out = Vector3()
        pair = None
        #  가장 큰 빨강·초록 = 가장 가까운 쌍. 빨강이 우현(오른쪽)에 있어야 규정대로 본 것
        if red and grn and red[0]['u'] > grn[0]['u']:
            br = bearing_deg(red[0]['u'], self.fx, self.cx)
            bg = bearing_deg(grn[0]['u'], self.fx, self.cx)
            out.x, out.y, out.z = 1.0, (br + bg) / 2.0, red[0]['u'] - grn[0]['u']
            pair = (red[0], grn[0])
        self.pub_gate.publish(out)
        return pair

    # ------------------------------------------------------------------ 탐색 부표
    def search(self, hsv):
        found = []
        for c in ('red', 'green', 'yellow'):
            for b in find_blobs(hsv, c, self.search_min_area, 2):
                b['brg'] = bearing_deg(b['u'], self.fx, self.cx)
                if abs(b['brg']) < self.search_max_brg:
                    found.append(b)
        found.sort(key=lambda b: -b['area'])
        out = Vector3()
        if found:
            b = found[0]
            out.x, out.y, out.z = float(COLOR_ID[b['color']]), b['brg'], b['area']
        self.pub_search.publish(out)
        return found[:1]

    # ------------------------------------------------------------------ 표식
    def placard(self, hsv, h, w):
        v0, v1 = int(h * self.pl_band[0]), int(h * self.pl_band[1])
        band = hsv[v0:v1]
        found = []
        for c in ('red', 'green', 'blue', 'orange', 'yellow'):
            for b in find_blobs(band, c, self.pl_area[0], 6, small=True, v0=v0):
                if b['area'] > self.pl_area[1] or b['w'] > 0.15 * w:
                    continue                        # 바다 · 하늘 · 도크 벽
                if not (0.5 < b['w'] / float(b['h']) < 2.0):
                    continue
                if b['y'] <= v0 + 1 or b['y'] + b['h'] >= v1 - 1:
                    continue                        # 띠 경계에 걸린 것 = 잘린 것
                b['shape'] = shape_of(b)
                b['brg'] = bearing_deg(b['u'], self.fx, self.cx)
                found.append(b)
        #  칸마다 가장 큰 것 하나.
        #  배 자세를 알면 : 각 표식의 예상 방위(배 위치 → 표식 자리)와 비교해 가장 가까운 베이에 배정한다.
        #                  (12-03 5차 시행 — 북향이 덜 맞은 채 화면 ±16 deg 로 나눠 서쪽 베이를 골랐다)
        #  모르면       : 화면 방위 ±16 deg 로 나눈다 (북향으로 표식 자리에 섰다고 보고)
        best = [None, None, None]
        exp = None
        if self.pose is not None:
            cx_, cy_, yaw = self.pose
            exp = []
            for (px, py) in self.pl_xy:
                rng = math.hypot(px - cx_, py - cy_)
                rel = math.degrees(math.atan2(math.sin(math.atan2(py - cy_, px - cx_) - yaw),
                                              math.cos(math.atan2(py - cy_, px - cx_) - yaw)))
                exp.append((-rel, rng))          # 화면 방위는 우현 + (ENU 반시계 + 의 반대)
        for b in found:
            if exp is not None:
                d = [abs(b['brg'] - e[0]) for e in exp]
                k = int(np.argmin(d))
                if d[k] > self.pl_gate_deg or exp[k][1] > self.pl_max_range:
                    continue
            else:
                k = 0 if b['brg'] < -self.pl_split else (2 if b['brg'] > self.pl_split else 1)
            if best[k] is None or b['area'] > best[k]['area']:
                best[k] = b
        for k in range(3):
            if best[k] is not None:
                self.votes[k].append((COLOR_ID[best[k]['color']], best[k]['shape']))
        out = Twist()
        col, shp = [0.0] * 3, [0.0] * 3
        for k in range(3):
            if len(self.votes[k]) >= self.pl_min_votes:
                cnt = collections.Counter(c for c, _ in self.votes[k])
                c, nc = cnt.most_common(1)[0]
                sc = collections.Counter(s for cc, s in self.votes[k] if cc == c and s > 0)
                if nc >= self.pl_min_votes:
                    col[k] = float(c)
                    if sc:
                        shp[k] = float(sc.most_common(1)[0][0])
        out.linear.x, out.linear.y, out.linear.z = col
        out.angular.x, out.angular.y, out.angular.z = shp
        self.pub_pl.publish(out)
        return [b for b in best if b is not None], (v0, v1), (col, shp)

    # ------------------------------------------------------------------
    def on_image(self, m):
        if self.fx is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        pair = self.gate(hsv, h * w)
        srch = self.search(hsv)
        pls, (v0, v1), (col, shp) = self.placard(hsv, h, w)
        self.n += 1
        if self.pub_dbg.get_subscription_count() == 0 and self.n % 50:
            return
        img = bgr.copy()
        cv2.line(img, (0, v0), (w, v0), (90, 90, 90), 1)
        cv2.line(img, (0, v1), (w, v1), (90, 90, 90), 1)
        for b in (pair or ()):
            cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), DRAW_BGR[b['color']], 2)
        for b in srch:
            cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), (255, 255, 255), 2)
        for b in pls:
            cv2.rectangle(img, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']), DRAW_BGR[b['color']], 1)
            cv2.putText(img, SHAPE_TXT[b['shape']], (b['x'], b['y'] - 3), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (255, 255, 255), 1, cv2.LINE_AA)
        txt = 'placard W/C/E: ' + ' '.join('%d%s' % (c, SHAPE_TXT[int(s)]) for c, s in zip(col, shp))
        cv2.putText(img, txt, (6, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        dbg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        dbg.header = m.header
        self.pub_dbg.publish(dbg)


def main():
    rclpy.init()
    rclpy.spin(CameraNode())


if __name__ == '__main__':
    main()
