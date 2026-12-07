#!/usr/bin/env python3
"""cloud_node.py — 라이다 점군에서 수면·자기 선체를 걷어 내고, 앞쪽 최근접 장애물을 낸다

  입력   /wamv/sensors/lidars/lidar_wamv_sensor/points   (PointCloud2, 라이다 좌표계 x 앞 · y 좌현 · z 위)
         /wamv/sensors/imu/imu/data                      (롤·피치만 쓴다)
  출력   /tp/points_filtered   (PointCloud2)  수평으로 돌린 뒤 수면 위 H_MIN 이상만 — Rviz2 확인용
         /tp/obstacle          (geometry_msgs/Vector3)
             x = 1 이면 앞쪽 부채꼴 안에 점이 있음, 0 이면 없음
             y = 최근접 거리 [m]   z = 그 점의 상대방위 [deg] (우현 +)
  수면 점을 줄째로 버리지 않고 높이로 거르는 까닭 (2026-12-03 실측)
    아래쪽 7 줄(-15 ~ -3 deg)이 6 ~ 31 m 에서 물을 친다. 하지만 장애물 구간에서는 같은 줄의
    40 ~ 50 % 가 차단벽·돔이다 (윗면 1.2 · 1.35 m 라 5 ~ 8 m 거리에서는 아래쪽 줄에만 잡힘).
    줄을 빼면 가까운 장애물도 함께 사라진다.
  수평으로 돌리는 까닭
    배가 1 도 숙이면 15 m 앞 점의 높이가 0.26 m 틀어진다. 수면 아래로 찍힌 점이 25 ~ 34 % 였다.

  판단·제어는 하지 않는다. 거리와 방위만 낸다 (요구조건 4-C2).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header

from percep_common import IMU, LIDAR_POINTS, OUT_QOS, SENSOR_QOS


class CloudNode(Node):
    def __init__(self):
        super().__init__('tp_cloud')
        p = self.declare_parameter
        self.h_lidar = p('lidar_height', 1.78).value      # 라이다 원점의 수면 위 높이 [m]
        self.h_min = p('h_min', 0.30).value               # 이보다 낮은 점 = 수면
        self.h_max = p('h_max', 4.0).value
        self.r_max = p('r_max', 40.0).value
        #  자기 선체 상자 (라이다 좌표계). 라이다가 base_link 앞 0.70 m 에 있다
        self.self_box = p('self_box', [-3.4, 2.0, -1.6, 1.6]).value   # x_min x_max y_min y_max
        self.fan_deg = p('fan_deg', 50.0).value           # 최근접을 찾는 앞쪽 반각
        self.roll = 0.0
        self.pitch = 0.0
        self.pub_pc = self.create_publisher(PointCloud2, '/tp/points_filtered', SENSOR_QOS)
        self.pub_ob = self.create_publisher(Vector3, '/tp/obstacle', OUT_QOS)
        self.create_subscription(Imu, IMU, self.on_imu, SENSOR_QOS)
        self.create_subscription(PointCloud2, LIDAR_POINTS, self.on_cloud, SENSOR_QOS)
        self.n = 0

    def on_imu(self, m):
        q = m.orientation
        self.roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))

    def on_cloud(self, m):
        rec = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        P = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        P = P[np.isfinite(P).all(1)]
        #  자기 선체 — 돌리기 전에 (선체에 붙어 있으므로)
        b = self.self_box
        own = (P[:, 0] > b[0]) & (P[:, 0] < b[1]) & (P[:, 1] > b[2]) & (P[:, 1] < b[3])
        P = P[~own]
        #  수평으로 — 몸체 좌표를 롤·피치만큼 되돌린다 (요는 상관없음)
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        R = np.array([[cp, sp * sr, sp * cr],
                      [0.0, cr, -sr],
                      [-sp, cp * sr, cp * cr]])
        L = P @ R.T
        h = L[:, 2] + self.h_lidar
        r = np.hypot(L[:, 0], L[:, 1])
        keep = (h > self.h_min) & (h < self.h_max) & (r < self.r_max)
        L = L[keep]
        r = r[keep]

        hdr = Header(stamp=m.header.stamp, frame_id=m.header.frame_id)
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
        self.pub_pc.publish(pc2.create_cloud(hdr, fields, L.astype(np.float32)))

        #  앞쪽 부채꼴의 최근접
        brg = -np.degrees(np.arctan2(L[:, 1], L[:, 0]))     # 우현 + (y 가 좌현이라 부호를 뒤집는다)
        fan = (L[:, 0] > 0) & (np.abs(brg) < self.fan_deg)
        out = Vector3()
        if fan.any():
            i = np.argmin(np.where(fan, r, np.inf))
            out.x, out.y, out.z = 1.0, float(r[i]), float(brg[i])
        else:
            out.x, out.y, out.z = 0.0, 99.0, 0.0
        self.pub_ob.publish(out)
        self.n += 1
        if self.n % 100 == 1:
            self.get_logger().info('점 %d -> 수면 위 %d, 앞쪽 최근접 %.1f m @ %+.0f deg'
                                   % (len(P), len(L), out.y, out.z))


def main():
    rclpy.init()
    rclpy.spin(CloudNode())


if __name__ == '__main__':
    main()
