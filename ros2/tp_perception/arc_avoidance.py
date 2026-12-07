#!/usr/bin/env python3
"""arc_avoidance.py — 대회(KABOAT2026) 아크뱅크 충돌회피 노드를 VRX 에 붙이는 어댑터

  쓰는 알고리즘 : kaboat2026/collision_avoidance_node_livox.py  (대회 코드 auto_usv_pkg 의 원본 사본, 수정 없음)
      아크뱅크(등속 원호 후보 21 개) · 아크별 clearance 점수 · 히스테리시스 · 자기운동 보정 ·
      전 아크 차단 시 단계적 지평 축소. 목표 방향이 비어 있으면 직진, 막히면 아크 회피.
  알려 주는 것은 최종점(goal_ned) 하나뿐이다 — 미리 짠 경로는 없다.

  이 파일이 하는 일 (이음새만)
    1. 원본이 import 하는 px4_msgs/OperationMode 를 std_msgs/Float32 로 대신한다 (VRX 에는 PX4 가 없다)
    2. 원본이 구독하는 토픽을 VRX · Simulink 토픽에서 만들어 준다
         /usv/state/position_ned  (Point, NED)      ← 오도메트리
         /usv/state/heading       (Float32, NED rad) ← 오도메트리
         /usv/state/goal_ned      (Point, NED)      ← Simulink /tp/mission/target (장애물 모드의 최종점)
         /fmu/out/operation_mode  (Float32)         ← Simulink /tp/mission/state 의 mode 6 → 3 (원본의 충돌회피 모드 번호)
         /livox/lidar                                ← /tp/arc_cloud (리맵) = VRX 라이다 점군 + 가상경계선 점
    3. 가상경계선(경계 로프)을 점으로 만들어 라이다 점군에 덧붙인다.  로프는 수면 위 0.3 m 의 가는 줄이라
       원본의 높이 컷에 걸려 안 보이므로, 아크뱅크가 로프 쪽 틈을 '열린 길'로 보고 파고들었다 (10차 시행).
       경계선은 대회에서도 주어지는 정보다 — 경로가 아니라 '넘으면 실격'인 벽.  게이트 두 곳은 비워 둔다
    4. 원본 노드를 WAM-V · 이 월드에 맞춘 파라미터로 띄운다 (아래 PARAMS — 원본 기본값과 다른 것만)
  출력은 원본 그대로 : /vfh/command (Simulink 는 같은 값을 Vector3 /tp/vfh 로 받는다) (Twist  linear.x = 속도, angular.z = 절대 NED 방위), /vfh/oa_flag, /vfh/debug_markers
  → Simulink 가 받아 선수각·속도 명령으로 쓴다 (제어는 Simulink). 대회 Simulink 의 mode 3 이음새와 같다.
"""
import math
import os
import sys
import types

import numpy as np

import rclpy
from geometry_msgs.msg import Point, Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32

from percep_common import LIDAR_POINTS, SENSOR_QOS

#  1. px4_msgs 대체 — 원본은 OperationMode.operation_mode 를 읽는다. Float32.data 로 받게 아래에서 콜백만 바꾼다
_px4 = types.ModuleType('px4_msgs')
_px4_msg = types.ModuleType('px4_msgs.msg')
_px4_msg.OperationMode = Float32
_px4.msg = _px4_msg
sys.modules.setdefault('px4_msgs', _px4)
sys.modules.setdefault('px4_msgs.msg', _px4_msg)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kaboat2026'))
import collision_avoidance_node_livox as ca  # noqa: E402  (원본 사본)

#  3. 경계 로프 (월드 haeyangnuri.sdf 의 obs_boundary, [북 동] 시작 → 끝). 게이트 틈은 뺐다
FENCE = [((-8, -70), (-8, -30)),        # 북
         ((-46, -70), (-46, -30)),      # 남
         ((-46, -30), (-21, -30)),      # 동 (진입 게이트 틈 북 -21 ~ -9)
         ((-9, -30), (-8, -30)),
         ((-46, -70), (-45, -70)),      # 서 (종료 게이트 틈 북 -45 ~ -33)
         ((-33, -70), (-8, -70))]
FENCE_STEP = 0.3                        # 점 간격 [m] (원본 군집 간격 0.6 m 안)
FENCE_Z = (-1.2, -0.9)                  # 라이다 기준 높이 → 수면 위 약 0.6 · 0.9 m (높이 컷 -1.45 ~ 1.0 안)
FENCE_RANGE = 20.0                      # 이 거리 안의 경계 점만
LIDAR_FWD = 0.7                         # 라이다가 배 중심보다 앞쪽인 거리 [m]


def _fence_points():
    pts = []
    for (n0, e0), (n1, e1) in FENCE:
        k = max(2, int(math.hypot(n1 - n0, e1 - e0) / FENCE_STEP) + 1)
        for t in np.linspace(0.0, 1.0, k):
            pts.append((n0 + t * (n1 - n0), e0 + t * (e1 - e0)))
    return np.array(pts)


FENCE_NE = _fence_points()

#  4. WAM-V(전장 4.9 m · 전폭 2.46 m) · 해양누리 장애물 구간에 맞춘 값 — 원본(대회 보트 0.9 m 급)과 다른 것만
PARAMS = {
    'sys.sensor_timeout_sec': 0.5,      # 라이다 10 Hz (원본 Livox 는 더 빠름)
    'sys.goal_timeout_sec': 0.0,        # 목표는 Simulink 가 계속 낸다
    'robot.max_speed_m_s': 0.9,         # 장애물 구간 속도 (setup.m U_OBS 와 맞춤)
    'robot.max_yaw_rate_deg_s': 12.0,   # E10: 지평 12 s 에서 rate x T = 144 deg (< 가드 150, 점수 랩 180) — 이전 20
    'robot.safety_radius_m': 2.0,       # 배 반폭 1.23 + 여유 0.77. 가장 좁은 목의 반폭이 4.05 m
    'plan.sim_time_sec': 12.0,          # E10: 아크 길이 0.9 x 12 = 10.8 m (22 m 벽의 절반) — 이전 5 s (4.5 m)
    'plan.sim_steps': 60,
    'plan.cmd_horizon_sec': 5.0,        # 명령 지평은 5 s 그대로 (rate x 5 = 60 deg)
    'plan.clearance_weight': 1.0,       # E10: 열린 쪽 선호 강화 — 이전 0.5
    'plan.clearance_scale_m': 1.5,
    'lidar.ignore_radius_m': 2.2,       # 자기 선체 (라이다가 선수 쪽 0.7 m 에 있음, 뒤쪽은 FOV ±120 로 잘림)
    'lidar.min_height_m': -1.45,        # 라이다가 수면 위 1.78 m → 수면 위 0.33 m 아래는 버림 (수면 · 경계 로프 부이)
    'lidar.max_height_m': 1.0,
    'lidar.ground_grid_m': 0.0,         # 높이 컷으로 수면을 이미 걷어 냄
    'lidar.cluster_min_points': 2,
    'lidar.cluster_max_gap_m': 0.6,
    'lidar.voxel_size_m': 0.15,
}


class ArcNode(ca.CollisionAvoidanceNodeLivox):
    """원본 노드 그대로. 모드 메시지만 Float32 로 받는다."""

    def _cb_op_mode(self, msg):
        self._op_mode = round(float(msg.data))


class Bridge(Node):
    """VRX · Simulink 토픽 → 원본 노드가 기대하는 토픽"""

    def __init__(self):
        super().__init__('tp_arc_bridge')
        self.p_pos = self.create_publisher(Point, '/usv/state/position_ned', 10)
        self.p_hdg = self.create_publisher(Float32, '/usv/state/heading', 10)
        self.p_goal = self.create_publisher(Point, '/usv/state/goal_ned', 10)
        self.p_mode = self.create_publisher(Float32, '/fmu/out/operation_mode', 10)
        self.mode = 0
        self.goal = None
        self.pose = None                                     # (북, 동, NED 선수각)
        self.p_cloud = self.create_publisher(PointCloud2, '/tp/arc_cloud', SENSOR_QOS)
        self.create_subscription(PointCloud2, LIDAR_POINTS, self.on_cloud, SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_odom, SENSOR_QOS)
        self.create_subscription(Twist, '/tp/mission/state', self.on_state, 10)
        self.create_subscription(Twist, '/tp/mission/target', self.on_target, 10)
        #  원본 출력 /vfh/command(Twist) 를 Simulink 용 /tp/vfh(Vector3 x=속도, y=절대 NED 방위, z=회피 중 플래그 /vfh/oa_flag)로 옮긴다
        #  (Simulink ROS 2 구독 블록의 Twist 버스가 같은 모델의 Twist 발행 블록과 어긋나 실행 오류가 남 — 값은 그대로)
        self.p_vfh = self.create_publisher(Vector3, '/tp/vfh', 10)
        self.oa = 0.0
        self.create_subscription(Bool, '/vfh/oa_flag', lambda m: setattr(self, 'oa', float(m.data)), 10)
        self.create_subscription(Twist, '/vfh/command', self.on_vfh, 10)
        self.create_timer(0.1, self.tick)

    def on_vfh(self, m):
        self.p_vfh.publish(Vector3(x=float(m.linear.x), y=float(m.angular.z), z=self.oa))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        psi = float(ca.pi2pi(math.pi / 2 - yaw))
        self.pose = (m.pose.pose.position.y, m.pose.pose.position.x, psi)
        self.p_pos.publish(Point(x=m.pose.pose.position.y, y=m.pose.pose.position.x))
        self.p_hdg.publish(Float32(data=psi))

    def on_cloud(self, m):
        """라이다 점군 + 가까운 경계선 점 (라이다 좌표 : x 앞, y 좌현, z 위) → /tp/arc_cloud"""
        xyz = ca._parse_pc2_xyz(m)
        if self.pose is not None:
            n, e, psi = self.pose
            c, s_ = math.cos(psi), math.sin(psi)
            dn = FENCE_NE[:, 0] - (n + LIDAR_FWD * c)
            de = FENCE_NE[:, 1] - (e + LIDAR_FWD * s_)
            near = dn * dn + de * de < FENCE_RANGE ** 2
            if near.any():
                xf = dn[near] * c + de[near] * s_
                yf = -(-dn[near] * s_ + de[near] * c)
                extra = np.concatenate([np.stack([xf, yf, np.full_like(xf, z)], 1) for z in FENCE_Z])
                xyz = np.concatenate([xyz, extra.astype(np.float32)])
        out = PointCloud2(header=m.header, height=1, width=len(xyz), is_bigendian=False,
                          point_step=12, row_step=12 * len(xyz), is_dense=True,
                          fields=[PointField(name=a, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                  for i, a in enumerate('xyz')])
        out.data = np.ascontiguousarray(xyz, dtype=np.float32).tobytes()
        self.p_cloud.publish(out)

    def on_state(self, m):
        self.mode = int(round(m.linear.z))

    def on_target(self, m):
        self.goal = (m.linear.x, m.linear.y)

    def tick(self):
        active = self.mode == 6
        self.p_mode.publish(Float32(data=3.0 if active else 1.0))
        if active and self.goal is not None:
            self.p_goal.publish(Point(x=float(self.goal[0]), y=float(self.goal[1])))


def main():
    rclpy.init(args=sys.argv + ['--ros-args', '-r', '/livox/lidar:=/tp/arc_cloud'])
    arc = ArcNode()
    arc.set_parameters([Parameter(k, value=v) for k, v in PARAMS.items()])
    arc._load_params()
    #  파라미터를 바꾼 뒤 원본 생성자가 미리 만든 아크뱅크를 다시 만든다 (원본 __init__ 과 같은 식)
    span, lim = arc.MAX_YAW_RATE * arc.CMD_T, math.radians(150.0)
    if span > lim:
        arc.MAX_YAW_RATE = lim / arc.CMD_T
    arc._rates = np.linspace(-arc.MAX_YAW_RATE, arc.MAX_YAW_RATE, arc.ARC_COUNT)
    arc._arc_unit = ca.simulate_arc_bank(1.0, arc._rates, arc.SIM_T, arc.SIM_DT)
    arc.get_logger().info('아크뱅크 %d 개 · 최대 %.0f deg/s · 지평 %.1f s · 안전반경 %.2f m · 속도 %.2f m/s'
                          % (arc.ARC_COUNT, math.degrees(arc.MAX_YAW_RATE), arc.SIM_T, arc.SAFETY_R, arc.MAX_SPEED))
    ex = MultiThreadedExecutor()
    ex.add_node(arc)
    ex.add_node(Bridge())
    ex.spin()


if __name__ == '__main__':
    main()
