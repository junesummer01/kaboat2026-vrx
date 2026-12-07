#!/usr/bin/env python3
"""release_node.py — Simulink 가 처음 추력을 내는 순간 배를 풀어 준다 (/vrx/release)

  VRX 의 배는 묶인 채로 뜬다. run_all.sh 가 바로 풀면 Simulink 를 켜기 전까지 물결에 떠밀린다.
  그래서 추진기 토픽 셋 가운데 하나라도 |추력| > 1 N 이 처음 들어오면 그때 한 번 푼다.
  제어 명령을 만들지 않는다 — 가제보 서비스를 한 번 부를 뿐이다.
"""
import os
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class Release(Node):
    def __init__(self):
        super().__init__('tp_release')
        self.done = False
        for s in ('left', 'right', 'bow'):
            self.create_subscription(Float64, '/wamv/thrusters/%s/thrust' % s, self.on_thrust, 10)
        self.get_logger().info('추력 명령을 기다린다 — 첫 명령이 오면 배를 푼다')

    def on_thrust(self, m):
        if self.done or abs(m.data) < 1.0:
            return
        self.done = True
        r = subprocess.run(['gz', 'topic', '-t', '/vrx/release', '-m', 'gz.msgs.Empty', '-p', ''],
                           env=os.environ, capture_output=True, text=True)
        self.get_logger().info('배를 풀었다 (/vrx/release, 종료코드 %d)' % r.returncode)


def main():
    rclpy.init()
    rclpy.spin(Release())


if __name__ == '__main__':
    main()
