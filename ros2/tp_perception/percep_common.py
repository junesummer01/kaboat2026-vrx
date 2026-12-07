"""percep_common.py — 인지 노드 공통부 (색 문턱값 · 덩어리 찾기 · 모양 판정 · 토픽 이름)

색 문턱값과 덩어리 찾기는 강의 제공 예제 TP_vrx_lite/tp_percep.py 의 것을 가져왔다.
모양 판정은 원형도(4*pi*A/P^2)를 더해 고쳤다 (17 m 에서 네모를 원으로 읽던 문제).
이 파일은 판단·제어를 하지 않는다. 화면에서 무엇이 어디에 보이는지만 낸다.
"""
import math

import cv2
import numpy as np
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
LIDAR_POINTS = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
IMU = '/wamv/sensors/imu/imu/data'

#  가제보 센서는 Best Effort 로 낸다. Reliable 로 구독하면 한 장도 못 받는다.
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
#  Simulink 쪽으로 내는 토픽 — Simulink ROS 2 블록 기본(Reliable)과 맞춘다
OUT_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)

#  색 번호 — Simulink(setup.m) 와 같은 약속
COLOR_ID = {'red': 1, 'green': 2, 'blue': 3, 'orange': 4, 'yellow': 5}
SHAPE_ID = {'triangle': 1, 'circle': 2, 'square': 3}

#  OpenCV HSV (H 0~179). tp_percep.py 의 값
COLORS = {
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green': [((40, 60, 40), (85, 255, 255))],
    'yellow': [((22, 90, 90), (34, 255, 255))],
    'blue': [((100, 90, 50), (130, 255, 255))],
    'orange': [((11, 120, 120), (21, 255, 255))],
}
DRAW_BGR = {'red': (40, 40, 230), 'green': (60, 200, 60), 'yellow': (40, 220, 230),
            'blue': (230, 120, 40), 'orange': (40, 150, 255)}
_K5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
_K3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


def color_mask(hsv, color, small=False):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in COLORS[color]:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = _K3 if small else _K5          # 작은 표식은 5x5 열림에 지워진다
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def find_blobs(hsv, color, min_area=60, top=None, small=False, v0=0):
    """색 덩어리를 큰 것부터. v0 는 띠를 잘라 넣었을 때 위쪽 오프셋."""
    mask = color_mask(hsv, color, small)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        out.append({'color': color, 'u': x + w / 2.0, 'v': y + h / 2.0 + v0,
                    'x': x, 'y': y + v0, 'w': w, 'h': h, 'area': a,
                    'fill': a / float(w * h), 'cnt': c})
    out.sort(key=lambda b: -b['area'])
    return out[:top] if top else out


def bearing_deg(u, fx, cx):
    """화면 가로 위치 → 선수 기준 상대방위 [deg], 우현 +."""
    return math.degrees(math.atan2(u - cx, fx))


def shape_of(b):
    """삼각형 · 원형 · 네모 판정. 꼭짓점 수 + 채움률 + 원형도 세 가지로 가른다.

    채움률(면적/외접사각형) : 삼각형 ~0.5, 원 ~0.785, 네모 ~1.0
    원형도(4 pi A / P^2)    : 삼각형 ~0.60, 네모 ~0.785, 원 ~0.9
    멀어서 모서리가 뭉개지면 네모의 채움률이 0.8 까지 떨어진다 — 그래서 원형도를 함께 본다.
    """
    c = b['cnt']
    peri = cv2.arcLength(c, True)
    if peri <= 0:
        return 0
    circ = 4.0 * math.pi * b['area'] / (peri * peri)
    n = len(cv2.approxPolyDP(c, 0.04 * peri, True))
    fill = b['fill']
    if n == 3 or fill < 0.62:
        return SHAPE_ID['triangle']
    if (n == 4 and fill > 0.78) or (fill > 0.86 and circ < 0.86):
        return SHAPE_ID['square']
    if circ > 0.80 and fill < 0.86:
        return SHAPE_ID['circle']
    return 0
