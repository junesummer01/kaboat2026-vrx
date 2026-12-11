#!/usr/bin/env python3
"""grab_frames.py — 배를 정해진 자리로 옮겨 가며 전방 카메라 사진을 모은다 (VLM 비교 실험용)

  python3 grab_frames.py --out DIR --tag A1 --truth "blue:square,green:circle,red:triangle"

  자리마다  gz set_pose 로 배를 옮김 → settle 초 기다림 → 사진 frames 장 + 그때의 카메라 자세를 저장
  저장      DIR/<tag>_p<k>_f<i>.png  과  DIR/frames.jsonl (한 줄 = 사진 한 장의 메타데이터)
  자리는 월드 ENU (x 동 · y 북 · yaw 북향 90 deg). 표식은 북 29.6 · 동 -8.6 / 0 / +8.6
  판단 · 제어는 하지 않는다. 배를 옮기는 것은 시험용 사진을 찍기 위한 순간이동뿐이다.
"""
import argparse
import json
import math
import os
import subprocess
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from percep_common import CAM_IMAGE, CAM_INFO, SENSOR_QOS

#  (이름, x 동, y 북, yaw deg) — WP1 부표(0, 10)와 도크 입구(북 22.5)를 비킨다
POSES = [
    ('look',     0.0, 13.5,  90.0),   # setup.m DOCK_LOOK 자리 — 실제 임무에서 표식을 보는 곳 (약 16 m)
    ('near',     0.0, 18.5,  90.0),   # 11 m — 양 끝 표식이 화면 가장자리에 걸림
    ('far',      6.0,  5.0,  90.0),   # 25 m — 표식이 작음, WP1 부표가 화면에 들어옴
    ('west',    -6.0, 13.5,  90.0),   # 서쪽으로 비켜 섬
    ('east',     6.0, 13.5,  90.0),   # 동쪽으로 비켜 섬
    ('yaw_r',    0.0, 13.5,  72.0),   # 선수가 18 deg 오른쪽
    ('yaw_l',    0.0, 13.5, 108.0),   # 선수가 18 deg 왼쪽
    ('far_w',   -5.0,  7.0,  80.0),   # 23 m · 서쪽 · 비스듬히
]


class Grabber(Node):
    def __init__(self):
        super().__init__('tp_grab_frames')
        self.bridge = CvBridge()
        self.img = None
        self.stamp = 0.0
        self.odom = None
        self.k = None
        self.create_subscription(Image, CAM_IMAGE, self.on_img, SENSOR_QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry',
                                 self.on_odom, SENSOR_QOS)

    def on_img(self, m):
        self.img = m
        self.stamp = time.time()

    def on_info(self, m):
        self.k = (float(m.k[0]), float(m.k[2]), int(m.width), int(m.height))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        #  camera_node 와 같이 카메라는 선체 앞 1.0 m
        x = m.pose.pose.position.x + 1.0 * math.cos(yaw)
        y = m.pose.pose.position.y + 1.0 * math.sin(yaw)
        self.odom = (x, y, yaw)

    def wait(self, sec):
        t = time.time() + sec
        while time.time() < t:
            rclpy.spin_once(self, timeout_sec=0.05)


def set_pose(world, x, y, yaw_deg):
    h = math.radians(yaw_deg) / 2.0
    req = ('name: "wamv", position: {x: %.3f, y: %.3f, z: 0.0}, '
           'orientation: {x: 0, y: 0, z: %.6f, w: %.6f}' % (x, y, math.sin(h), math.cos(h)))
    r = subprocess.run(['gz', 'service', '-s', '/world/%s/set_pose' % world,
                        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req', req], capture_output=True, text=True)
    return 'true' in r.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--tag', required=True)
    ap.add_argument('--truth', required=True, help='서,가운데,동  예 blue:square,green:circle,red:triangle')
    ap.add_argument('--world', default='haeyangnuri')
    ap.add_argument('--frames', type=int, default=15)
    ap.add_argument('--settle', type=float, default=4.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    truth = [s.split(':') for s in a.truth.split(',')]

    rclpy.init()
    g = Grabber()
    g.wait(2.0)
    if g.img is None or g.k is None:
        raise SystemExit('카메라 영상이 안 들어옴 — 시뮬레이터가 떠 있나?')
    meta = open(os.path.join(a.out, 'frames.jsonl'), 'a', encoding='utf-8')
    for p, (name, x, y, yaw) in enumerate(POSES):
        ok = set_pose(a.world, x, y, yaw)
        g.wait(a.settle)
        ok = ok and set_pose(a.world, x, y, yaw)   # 물결에 밀린 것을 한 번 더 바로잡는다
        g.wait(1.5)
        last = 0.0
        for i in range(a.frames):
            while g.stamp <= last:
                g.wait(0.02)
            last = g.stamp
            f = '%s_p%d_f%02d.png' % (a.tag, p, i)
            cv2.imwrite(os.path.join(a.out, f), g.bridge.imgmsg_to_cv2(g.img, desired_encoding='bgr8'))
            cam = g.odom
            meta.write(json.dumps({
                'file': f, 'tag': a.tag, 'pose_id': p, 'pose_name': name, 'frame': i,
                'cmd_pose': [x, y, yaw], 'cam_pose': [cam[0], cam[1], math.degrees(cam[2])] if cam else None,
                'fx': g.k[0], 'cx': g.k[1], 'width': g.k[2], 'height': g.k[3],
                'truth': truth, 'set_pose_ok': ok}, ensure_ascii=False) + '\n')
            meta.flush()
        print('%s  %-6s  %s  사진 %d 장' % (a.tag, name, 'ok' if ok else 'set_pose 실패', a.frames), flush=True)
    meta.close()
    g.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
