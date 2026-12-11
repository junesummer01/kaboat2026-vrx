#!/usr/bin/env python3
"""viz_node.py — 미션 상태를 Rviz2 마커로 보인다 (보기 전용. 제어·판단 없음)

  입력   /wamv/sensors/position/ground_truth_odometry   배 자세 (월드 ENU)
         /tp/mission/state    geometry_msgs/Twist  linear = (sid, seg, mode)  angular = (aux, bay, dirc)
         /tp/mission/target   geometry_msgs/Twist  linear = (tx, ty, tpsi)    angular = (px, py, psi_ref)
                              — Simulink(TP_auto/Mission) 가 낸다. 좌표는 NED [북 동], 각은 북에서 시계방향
         /tp/obstacle         앞쪽 최근접 장애물 (cloud_node)
  출력   TF  world → wamv/wamv/base_link     (Rviz2 Fixed Frame 을 world 로 두면 코스 위로 배가 움직인다)
         /tp/viz              visualization_msgs/MarkerArray
             course   게이트 · WP 링 · 도크 · 탐색 부표와 선회 원 · 장애물 경로 · 가상경계선 (setup.m 을 읽어 그림)
             mission  지금 상태 이름 · 구간, 목표점, 따라가는 직선(직전 점 → 목표점), 선수각 명령 화살표,
                      고른 베이, 지금 도는 부표의 원, 지나온 항적, 최근접 장애물
  코스 좌표는 setup.m 의 행렬을 그대로 읽는다 — Simulink 와 같은 값을 보장하려고.
"""
import math
import os
import re

import rclpy
from geometry_msgs.msg import Point, TransformStamped, Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from percep_common import SENSOR_QOS

STATES = ['Wait', 'Gates', 'WP1Go', 'WP1Hold', 'DockLook', 'DockId', 'DockAlign', 'DockIn', 'DockStay',
          'DockOut', 'SearchGo', 'SearchLook', 'SearchCircle', 'WP2Go', 'WP2Hold', 'Obstacle', 'Goal',
          'Done', 'DockExit', 'DockVia', 'WP2Via', 'ObsEntry', 'ObsDetour', 'ScanGo', 'ScanSpin', 'BuoyGo', 'BuoyOrbit']
SEGS = ['출발 대기', '1 항로추종', '2 위치유지 WP1', '3 도킹', '4 탐색', '5 위치유지 WP2', '6 장애물회피', '7 종료 게이트']
MODES = ['정지', '게이트 LOS', '접근', '위치유지', '옆걸음', '부표 선회', '아크뱅크 회피']
COL = {1: (1, .1, .1), 2: (.1, .8, .2), 3: (.2, .3, 1), 4: (1, .5, 0), 5: (1, .9, .1)}


def read_setup(path):
    """setup.m 에서 NAME = [ ... ]; 꼴 행렬을 읽는다 (주석 제거). 행은 ; 또는 줄바꿈으로 가른다."""
    txt = open(path, encoding='utf-8').read()
    out = {}
    for m in re.finditer(r'^([A-Z][A-Z0-9_]*)\s*=\s*\[(.*?)\];', txt, re.S | re.M):
        body = '\n'.join(l.split('%')[0] for l in m.group(2).split('\n'))
        rows = [r for r in re.split(r'[;\n]', body) if r.strip()]
        try:
            out[m.group(1)] = [[float(v) for v in r.replace(',', ' ').split()] for r in rows]
        except ValueError:
            pass        # 식이 섞인 줄 (예: WP1_NE + [...]) 은 건너뛴다
    return out


def P(n, e, z=0.3):
    """NED [북 동] → 월드 ENU Point"""
    return Point(x=float(e), y=float(n), z=float(z))


class Viz(Node):
    def __init__(self):
        super().__init__('tp_viz')
        here = os.path.dirname(os.path.abspath(__file__))
        self.cfg = read_setup(os.path.join(here, '..', '..', 'setup.m'))
        self.tfb = TransformBroadcaster(self)
        self.pub = self.create_publisher(MarkerArray, '/tp/viz', 10)
        self.pose = None
        self.st = None
        self.tg = None
        self.ob = None
        self.trail = []
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_odom, SENSOR_QOS)
        self.create_subscription(Twist, '/tp/mission/state', lambda m: setattr(self, 'st', m), 10)
        self.create_subscription(Twist, '/tp/mission/target', lambda m: setattr(self, 'tg', m), 10)
        self.create_subscription(Vector3, '/tp/obstacle', lambda m: setattr(self, 'ob', m), 10)
        self.create_timer(0.2, self.tick)
        self.create_timer(2.0, self.course)
        self.get_logger().info('setup.m 에서 읽은 행렬 %d 개 — Rviz2 Fixed Frame = world' % len(self.cfg))

    # ------------------------------------------------------------------
    def on_odom(self, m):
        self.pose = m.pose.pose
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = 'world'
        t.child_frame_id = 'wamv/wamv/base_link'
        t.transform.translation.x = m.pose.pose.position.x
        t.transform.translation.y = m.pose.pose.position.y
        t.transform.translation.z = m.pose.pose.position.z
        t.transform.rotation = m.pose.pose.orientation
        self.tfb.sendTransform(t)
        p = (m.pose.pose.position.y, m.pose.pose.position.x)
        if not self.trail or math.hypot(p[0] - self.trail[-1][0], p[1] - self.trail[-1][1]) > 0.5:
            self.trail.append(p)

    def mk(self, ns, i, typ, rgb, a=1.0, sx=0.3, sy=None, sz=None):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = sx, sy if sy else sx, sz if sz else sx
        m.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))
        return m

    def circle(self, ns, i, n, e, r, rgb, w=0.12, a=0.8):
        m = self.mk(ns, i, Marker.LINE_STRIP, rgb, a, w)
        m.points = [P(n + r * math.cos(t * math.pi / 24), e + r * math.sin(t * math.pi / 24)) for t in range(49)]
        return m

    # ------------------------------------------------------------------ 코스 (2 초마다)
    def course(self):
        c, A, i = self.cfg, [], 0
        for n, e in c.get('GATE_NE', []):
            for de, rgb in ((4.5, COL[1]), (-4.5, COL[2])):
                m = self.mk('course', i, Marker.SPHERE, rgb, 1, 1.5); m.pose.position = P(n, e + de, 0.4); A.append(m); i += 1
        for key in ('WP1_NE', 'WP2_NE'):
            if key in c:
                n, e = c[key][0]
                A.append(self.circle('course', i, n, e, 5.0, (1, .6, .15))); i += 1
        bay = c.get('BAY_E', [[-8.6, 0, 8.6]])[0]
        m = self.mk('course', i, Marker.LINE_LIST, (.3, .4, 1), 1, 0.4); i += 1
        segs = [((22.5, -13.2), (29.8, -13.2)), ((29.8, -13.2), (29.8, 13.2)), ((29.8, 13.2), (22.5, 13.2))]
        segs += [((22.5, b + 4.3), (29.8, b + 4.3)) for b in bay[:2]]
        for a_, b_ in segs:
            m.points += [P(*a_, 1.0), P(*b_, 1.0)]
        A.append(m)
        for n, e, col in c.get('SEARCH_NEC', []):
            rgb = COL.get(int(col), (1, 1, 1))
            m = self.mk('course', i, Marker.CYLINDER, rgb, 1, 1.2, 1.2, 2.0); m.pose.position = P(n, e, 0.8); A.append(m); i += 1
            A.append(self.circle('course', i, n, e, c.get('SEARCH_R', [[5.0]])[0][0] if 'SEARCH_R' in c else 5.0, rgb, 0.06, 0.5)); i += 1
        if 'GEOFENCE' in c:
            g = c['GEOFENCE'][0]
            m = self.mk('course', i, Marker.LINE_STRIP, (1, .15, .15), 1, 0.2); i += 1
            m.points = [P(g[0], g[2]), P(g[1], g[2]), P(g[1], g[3]), P(g[0], g[3]), P(g[0], g[2])]
            A.append(m)
        if 'OBS_NE' in c:
            m = self.mk('course', i, Marker.LINE_STRIP, (.9, .9, .9), 0.6, 0.08); i += 1
            m.points = [P(n, e, 0.2) for n, e in c['OBS_NE']]
            A.append(m)
        self.pub.publish(MarkerArray(markers=A))

    # ------------------------------------------------------------------ 미션 (5 Hz)
    def tick(self):
        if self.pose is None:
            return
        A = []
        bn, be = self.pose.position.y, self.pose.position.x
        m = self.mk('mission', 0, Marker.LINE_STRIP, (1, .9, .1), 0.9, 0.15)
        m.points = [P(n, e, 0.2) for n, e in self.trail[-3000:]]
        if len(m.points) > 1:
            A.append(m)
        txt = '상태 정보 없음 (Simulink 대기)'
        if self.st is not None and self.tg is not None:
            sid, seg, mode = int(self.st.linear.x), int(self.st.linear.y), int(self.st.linear.z)
            aux, bay, dirc = self.st.angular.x, int(self.st.angular.y), self.st.angular.z
            tx, ty, tpsi = self.tg.linear.x, self.tg.linear.y, self.tg.linear.z
            px, py, pref = self.tg.angular.x, self.tg.angular.y, self.tg.angular.z
            name = STATES[sid] if 0 <= sid < len(STATES) else '?'
            txt = '%s\n구간 %s · %s' % (name, SEGS[seg] if 0 <= seg < len(SEGS) else '?',
                                     MODES[mode] if 0 <= mode < len(MODES) else '?')
            if mode == 5:
                txt += ' (%s)' % ('시계' if aux > 0 else '반시계')
            g = self.mk('mission', 1, Marker.SPHERE, (1, .2, 1), 0.9, 1.0); g.pose.position = P(tx, ty, 0.5); A.append(g)
            if mode == 1:
                l = self.mk('mission', 2, Marker.LINE_STRIP, (1, .2, 1), 0.9, 0.12)
                l.points = [P(px, py, 0.3), P(tx, ty, 0.3)]; A.append(l)
            else:
                l = self.mk('mission', 2, Marker.LINE_STRIP, (1, .2, 1), 0.6, 0.06)
                l.points = [P(bn, be, 0.3), P(tx, ty, 0.3)]; A.append(l)
            ar = self.mk('mission', 3, Marker.ARROW, (1, .1, .1), 1, 0.25, 0.5, 0.5)
            ar.points = [P(bn, be, 1.5), P(bn + 6 * math.cos(pref), be + 6 * math.sin(pref), 1.5)]; A.append(ar)
            if mode == 5:
                A.append(self.circle('mission', 4, tx, ty, 5.0, (1, .2, 1), 0.2, 0.9))
            else:
                d = self.mk('mission', 4, Marker.SPHERE, (0, 0, 0), 0.0, 0.1); d.action = Marker.DELETE; A.append(d)
            if 1 <= bay <= 3:
                b = self.cfg.get('BAY_E', [[-8.6, 0, 8.6]])[0][bay - 1]
                h = self.mk('mission', 5, Marker.CUBE, (1, .2, 1), 0.35, 7.0, 7.0, 0.2)
                h.pose.position = P(26.0, b, 0.1); A.append(h)
        t = self.mk('mission', 6, Marker.TEXT_VIEW_FACING, (1, 1, 1), 1, 1.0, 1.0, 1.4)
        t.text = txt; t.pose.position = P(bn, be, 5.0); A.append(t)
        if self.ob is not None and self.ob.x > 0.5 and self.ob.y < 15:
            yaw = math.atan2(2 * (self.pose.orientation.w * self.pose.orientation.z), 1 - 2 * self.pose.orientation.z ** 2)
            psi = math.pi / 2 - yaw
            a = psi + math.radians(self.ob.z)
            o = self.mk('mission', 7, Marker.LINE_STRIP, (1, .4, 0), 1, 0.15)
            o.points = [P(bn, be, 1.0), P(bn + self.ob.y * math.cos(a), be + self.ob.y * math.sin(a), 1.0)]
            A.append(o)
        else:
            o = self.mk('mission', 7, Marker.LINE_STRIP, (1, .4, 0), 0.0, 0.1); o.action = Marker.DELETE; A.append(o)
        self.pub.publish(MarkerArray(markers=A))


def main():
    rclpy.init()
    rclpy.spin(Viz())


if __name__ == '__main__':
    main()
