"""
Spawn pose GUI for CARLA 0.10.0 (standalone PyQt5, no ROS).

Draws HD map shapefiles (any dataset under maps/, KIAPI by default) in CARLA coordinates, overlays the
map spawn points and the ego vehicle of a running server, and moves the ego vehicle to a picked or hand
placed pose (set_transform), or spawns it there if no vehicle with the role_name exists. A vehicle
spawned here stays on the server: start the bridge with operation_mode:=attach to take it over.

The Traffic tab lists and controls all server NPC vehicles (role_name autopilot, including bridge-spawned)
and walkers via the Traffic Manager: counts, behavior, and manual spawn at the current map pose.

View: right = CARLA x (east), down = CARLA y (south; CARLA is left handed), so north is up.
SHP -> CARLA follows the OpenDRIVE header of the loaded map (geoReference proj string and offset):
x = E - offset.x, y = -(N - offset.y), z = altitude - offset.z. Offline the KIAPI offset (--offset)
is used.

Mouse on the map:
  left:         pick mode: select the spawn point under the cursor
                manual mode: press sets the position, dragging sets the heading. With "snap to lane"
                the position and heading come from the nearest A2_LINK lane centre line.
  right/middle: drag to pan
  wheel:        zoom around the cursor

Usage:
  ros2 run kiapi_carla_bridge carla_gui
  ros2 run kiapi_carla_bridge carla_gui --offline
  ros2 run kiapi_carla_bridge carla_gui --host 192.168.13.7 --filter vehicle.lincoln.mkz
  ros2 run kiapi_carla_bridge carla_gui --config <bridge config yaml>
  ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml gui:=true
"""

import argparse
import datetime
import html
import math
import os
import queue
import shlex
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import yaml
from PyQt5.QtCore import QDate, QLocale, QPointF, QRectF, QRegExp, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import (
    QBrush, QColor, QDoubleValidator, QFont, QPainter, QPainterPath, QPen, QPolygonF,
    QRegExpValidator,
)
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QDateEdit, QDoubleSpinBox, QFormLayout,
    QGraphicsDropShadowEffect, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget,
    QListWidgetItem, QMainWindow, QMessageBox, QPlainTextEdit, QPushButton, QRadioButton, QScrollArea,
    QSizePolicy, QSlider, QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

from kiapi_carla_bridge.carla_010.bridge.view_params import PITCH_LIMIT, VIEW_DEFAULTS, view_param_error
from kiapi_carla_bridge.carla_010.gui import process_runner as pr
from kiapi_carla_bridge.carla_010.gui import time_weather as tw
from kiapi_carla_bridge.carla_010.gui import traffic_control as tc
from kiapi_carla_bridge.carla_010.teleoperation.display_config import (
    DEFAULT_DISPLAY, DEFAULT_OBJECT_MODELS, OBJECT_LABELS,
)
from kiapi_carla_bridge.modes import (EVALUATE_TRUTH_SOURCES, PUBLISH_MODES, SUBSCRIBE_MAP_FRAMES,
                                      SUBSCRIBE_SOURCES, TRANSFORM_MODES)

TELEOP_DISPLAY_KEYS = tuple(DEFAULT_DISPLAY.keys())
TELEOP_NULL_MODEL = '(none)'

# OpenDRIVE header offset of the KIAPI map (geoReference: UTM zone 52N, same as the shapefiles).
KIAPI_OFFSET = (444800.0, 3944600.0, 40.0)
UTM52N_EPSG = 32652
# HD map datasets (NGII "(B110)정밀도로지도_*" folders) under share/kiapi_carla_bridge/maps.
MAPS_SUBDIR = 'maps'
MAP_PREFIX = '(B110)정밀도로지도_'
DEFAULT_MAP = 'KIAPI'

# name, label, kind, color, width, dashed, visible at start (drawn in this order). Colors follow the
# connect_node SHP map (shp_visualize.py); A2_LINK and A1_NODE are not drawn there.
LAYERS = (
    ('A5_PARKINGLOT', 'A5 주차장', 'polygon', '#90be6d', 1.2, True, True),
    ('C3_VEHICLEPROTECTIONSAFETY', 'C3 방호시설', 'line', '#888899', 2.0, False, True),
    ('C4_SPEEDBUMP', 'C4 과속방지턱', 'polygon', '#f8961e', 1.5, True, True),
    ('B3_SURFACEMARK', 'B3 노면표시', 'polygon', '#43aa8b', 1.0, False, True),
    ('B1_SAFETYSIGN', 'B1 안전표지', 'polygon', '#f3722c', 1.2, False, False),
    ('A2_LINK', 'A2 차로중심선', 'line', '#2f5d8a', 1.0, False, True),
    ('B2_SURFACELINEMARK', 'B2 차선', 'line', '#ffffff', 1.5, False, True),
    ('C1_TRAFFICLIGHT', 'C1 신호등', 'point', '#277da1', 1.0, False, True),
    ('C6_POSTPOINT', 'C6 지주', 'point', '#9c89b8', 1.0, False, False),
    ('A1_NODE', 'A1 노드', 'point', '#6b6b7a', 1.0, False, False),
)
# Layers of the newer NGII schema (NT/RM/SF) drawn as the LAYERS entry they correspond to.
LAYER_ALIASES = {
    'A1_NODE': ('NT1_NODE',),
    'A2_LINK': ('NT2_LINK',),
    'B1_SAFETYSIGN': ('SF2_TRAFFICSIGN',),
    'B2_SURFACELINEMARK': ('RM1_LANELINE',),
    'B3_SURFACEMARK': ('RM2_ROADMARKING',),
    'C1_TRAFFICLIGHT': ('SF3_TRAFFICLIGHT',),
    'C3_VEHICLEPROTECTIONSAFETY': ('SF1_BARRIER',),
    'C4_SPEEDBUMP': ('SF5_SPEEDBUMP',),
    'C6_POSTPOINT': ('SF4_SUPPORTPOST',),
}
TYPE_COLUMNS = ('Type', 'type', 'LineType')
# Zoomed out below OVERVIEW_ZOOM [px/m] only these line layers are drawn, simplified to OVERVIEW_TOLERANCE [m]
# (about 1/20 of the points). Other maps in view are loaded in the background; up to MAX_CACHED_MAPS that
# are out of view stay loaded.
OVERVIEW_LAYERS = ('A2_LINK', 'B2_SURFACELINEMARK', 'C3_VEHICLEPROTECTIONSAFETY')
OVERVIEW_TOLERANCE = 2.0
OVERVIEW_ZOOM = 0.3
MAX_CACHED_MAPS = 12
COLOR_MAP_PENDING = QColor('#5a5a6a')

POSE_KEYS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
# CARLA VehicleLightState bit flags (int values match the Python API). All = OR of these bits
# (2047), not VehicleLightState.All (0xFFFFFFFF), so get_light_state matches what we set.
VEHICLE_LIGHT_FLAGS = (
    ('Position', 1),
    ('LowBeam', 2),
    ('HighBeam', 4),
    ('Brake', 8),
    ('RightBlinker', 16),
    ('LeftBlinker', 32),
    ('Reverse', 64),
    ('Fog', 128),
    ('Interior', 256),
    ('Special1', 512),
    ('Special2', 1024),
)
VEHICLE_LIGHT_ALL = sum(bit for _, bit in VEHICLE_LIGHT_FLAGS)


def format_light_state(mask):
    """Human-readable VehicleLightState mask, e.g. '3 · Position|LowBeam'."""
    mask = int(mask)
    names = [name for name, bit in VEHICLE_LIGHT_FLAGS if mask & bit]
    return '{} · {}'.format(mask, '|'.join(names) if names else 'NONE')


# Bounding box (half length, half width, centre x) until the ego vehicle reports its own.
DEFAULT_EXTENT = (2.35, 0.95, 0.0)
# ground_projection hits on these are the vehicle itself or traffic, not the road.
NON_GROUND_LABELS = ('Car', 'Truck', 'Bus', 'Motorcycle', 'Bicycle', 'Pedestrians', 'Rider', 'Train')
PICK_RADIUS_PX = 12.0
DRAG_MIN_PX = 6.0
# A2_LINK does not cover every drivable area (e.g. the circular track), so far links are not snapped to.
SNAP_MAX_DIST = 5.0
MIN_ZOOM, MAX_ZOOM = 0.003, 60.0
SPAWN_NUMBER_MIN_ZOOM = 1.5
GRID_CELLS = (2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0, 10000.0, 20000.0,
              50000.0)
GRID_MIN_PX = 80.0

COLOR_MAP_BG = QColor('#121214')
COLOR_EGO = QColor('#3498db')
COLOR_POSE = QColor('#e67e22')
COLOR_SPAWN = QColor('#2ecc71')
COLOR_HOVER = QColor('#f1c40f')
CONN_COLORS = {'offline': '#4b4b5a', 'connecting': '#f1c40f', 'connected': '#2ecc71', 'error': '#e74c3c'}
LOG_COLORS = {'info': '#c8d0d8', 'ok': '#2ecc71', 'warn': '#f1c40f', 'error': '#e74c3c'}

# Same colors and words as the teleoperation DPU launcher.
STATE_COLORS = {pr.OFF: '#4b4b5a', pr.STARTING: '#f1c40f', pr.RUNNING: '#2ecc71', pr.STOPPING: '#e67e22',
                pr.FAILED: '#e74c3c'}
STATE_TEXT = {pr.OFF: '꺼짐', pr.STARTING: '시작 중', pr.RUNNING: '실행 중', pr.STOPPING: '종료 중', pr.FAILED: '실패'}
ACTIVE_STATES = (pr.STARTING, pr.RUNNING, pr.STOPPING)
# Command cards of the run tab: id, title, description, process spec.
COMMANDS = (
    ('bridge', '브리지',
     '1) mode publish/subscribe · 2) publish: vehicle+TF · 3) subscribe: source(센서 ego). '
     '표시만이면 teleop/Autoware 표시 카드. param wired_rtsp_broadcast면 CARLA PC broadcast '
     '(host loopback, MediaMTX, mux로 vehicle_control_cmd 구독)',
     pr.CommandSpec(r'carla_simple_bridge_node_010( |$)', r'__ns:=/guest', startup_sec=5.0)),
    ('rtsp_stream', 'RTSP stream',
     '원격 PC: RTSP/mux 구독 → 로컬 DDS 센서, vehicle_control_cmd를 mux로 broadcast 측에 중계 '
     '(carla_rtsp_stream_010)',
     pr.CommandSpec(r'carla_rtsp_stream_010( |$)', startup_sec=5.0)),
    ('tracking', '트래킹 카메라', '서버 화면(spectator)이 ego 차량을 따라감',
     pr.CommandSpec(r'carla_simple_tracking_camera_010( |$)', startup_sec=3.0)),
    ('guest', '게스트 브리지',
     '다른 브리지가 tick하는 서버에 게스트 차량 추가. mode, vehicle, config, CARLA role_name 선택 '
     '(기본 mkz/wifi_guest, role_name guest_vehicle). ROS 토픽은 /carla/ego_vehicle',
     pr.CommandSpec(r'carla_simple_bridge_node_010 .*__ns:=/guest', startup_sec=5.0)),
    ('teleop_display', 'teleop 표시',
     'teleop pose·장애물 표시만 (센서 없음). 브리지 subscribe 없이 이 카드만으로 충분',
     pr.CommandSpec(r'carla_teleop_display_010( |$)', startup_sec=3.0)),
    ('autoware_display', 'Autoware 표시',
     'Autoware ego·장애물·trajectory 표시만 (센서 없음). 브리지 subscribe 없이 이 카드만으로 충분',
     pr.CommandSpec(r'carla_autoware_display_010( |$)', startup_sec=3.0)),
    ('net_check', '네트워크 점검', 'ping, TCP, RPC 지연 측정 (1회)', pr.CommandSpec(startup_sec=1.0, one_shot=True)),
    ('vehicle_info', '차량 정보', 'blueprint의 Autoware vehicle_info 값 (1회)',
     pr.CommandSpec(startup_sec=1.0, one_shot=True)),
)
# mode.operation of the bridge card; guest has its own card.
BRIDGE_OPERATIONS = ('own', 'attach', 'passive_attach')
# Bridge card mode options: key, config default, tooltip.
# UI order: 1) transform (publish/subscribe) 2) publish: vehicle+TF 3) subscribe: source.
BRIDGE_MODE_OPTIONS = (
    ('transform', 'publish', '1) 메인: publish CARLA→odometry/TF · subscribe 외부 pose→ego+센서 · '
                             'none odometry만. 표시만이면 teleop/Autoware 표시 카드'),
    ('publish', 'direct', '2) publish: ego pose TF 방식 (docs/localization_modes.md)'),
    ('subscribe', 'autoware', '3) subscribe 소스: autoware (/localization/kinematic_state), '
                              'teleop (/server/display_out). 표시만이면 표시 카드 사용'),
    ('operation', 'own', 'own: 스폰하고 tick · attach: role_name 차량을 이어받고 tick · '
                         'passive_attach: 다른 클라이언트의 tick과 차량을 따라감'),
)
TELEOP_NODE = '/teleoperation/teleop_display'
TELEOP_CONFIG = 'teleoperation/teleop_display.yaml'
TELEOP_CAMERA_MODES = ('none', 'vehicle', 'infra', 'manual')
AUTOWARE_NODE = '/autoware/autoware_display'
AUTOWARE_CONFIG = 'autoware/autoware_display.yaml'
AUTOWARE_CAMERA_MODES = ('none', 'ego')
# Display cards moving the spectator: node, camera mode / view option keys, mode following the vehicle,
# mode releasing the spectator for the free camera buttons.
DISPLAY_CAMERAS = {
    'teleop_display': (TELEOP_NODE, 'camera_mode', 'camera_view', 'vehicle', 'manual'),
    'autoware_display': (AUTOWARE_NODE, 'aw_camera_mode', 'aw_camera_view', 'ego', 'none'),
}
TRACKING_NODE = '/carla_simple_tracking_camera'
TRACKING_VIEWS = ('chase', 'top', 'free')
# Free camera buttons: label, tooltip, row offset, (forward, right, up, yaw, pitch) in steps.
CAMERA_BUTTONS = (
    ('↑', '앞으로', 0, (1, 0, 0, 0, 0)), ('↓', '뒤로', 0, (-1, 0, 0, 0, 0)),
    ('←', '왼쪽으로', 0, (0, -1, 0, 0, 0)), ('→', '오른쪽으로', 0, (0, 1, 0, 0, 0)),
    ('⇑', '위로 (높이)', 0, (0, 0, 1, 0, 0)), ('⇓', '아래로 (높이)', 0, (0, 0, -1, 0, 0)),
    ('↺', '왼쪽으로 돌기', 1, (0, 0, 0, -1, 0)), ('↻', '오른쪽으로 돌기', 1, (0, 0, 0, 1, 0)),
    ('⤴', '위 보기', 1, (0, 0, 0, 0, 1)), ('⤵', '아래 보기', 1, (0, 0, 0, 0, -1)),
)
# View adjust buttons of a following camera: label, tooltip, action, sign.
VIEW_BUTTONS = (
    ('⟲', '차량 주위로 왼쪽 회전 (top: 화면 회전)', 'orbit', -1), ('⟳', '차량 주위로 오른쪽 회전 (top: 화면 회전)', 'orbit', 1),
    ('↑', '카메라 올리기', 'height', 1), ('↓', '카메라 내리기', 'height', -1),
    ('＋', '확대 (chase: 가까이, top: 낮게)', 'zoom', -1), ('−', '축소 (chase: 멀리, top: 높게)', 'zoom', 1),
    ('⤴', '위로 보기 (chase)', 'pitch', 1), ('⤵', '아래로 보기 (chase)', 'pitch', -1),
    ('⌂', '차량 config 기본값으로 되돌리기', 'reset', 0),
)
VIEW_APPLY_DELAY_MS = 300
WEATHER_APPLY_DELAY_MS = 200
TIME_FLOW_PERIOD_MS = 500
MIN_TOP_HEIGHT = 1.0
# The 0.10 server clamps the spectator pitch to +-89 deg (and +-90 is gimbal locked anyway).
SPECTATOR_PITCH_LIMIT = PITCH_LIMIT

APP_QSS = """
QMainWindow, QWidget { background-color: #121218; color: #d8d8e0; font-size: 12px; }
QPushButton {
    background-color: #1f2430; color: #d8d8e0; border: 1px solid #2f3545;
    border-radius: 6px; padding: 6px 14px; font-weight: 600;
}
QPushButton:hover { background-color: #283044; border-color: #38bdf8; }
QPushButton:disabled { color: #555; border-color: #24242e; }
QPushButton#primary { background-color: #1c2438; color: #38bdf8; border-color: #38bdf8; }
QPushButton#primary:hover { background-color: #243048; color: #5ec8ff; border-color: #5ec8ff; }
QPushButton#primary:disabled { background-color: #1f2430; color: #555; border-color: #24242e; }
QPushButton#arrow { padding: 2px 0px; min-width: 32px; max-width: 32px; min-height: 26px; font-size: 16px; }
QLineEdit, QSpinBox, QDoubleSpinBox, QDateEdit {
    background-color: #14141a; color: #e2e2e8; border: 1px solid #2a2a34;
    border-radius: 6px; padding: 5px 8px;
}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QDateEdit:focus { border-color: #38bdf8; }
QSlider::groove:horizontal { height: 4px; background: #2a2a34; border-radius: 2px; }
QSlider::sub-page:horizontal { background: #38bdf8; border-radius: 2px; }
QSlider::sub-page:horizontal:disabled { background: #3a3a48; }
QSlider::handle:horizontal { background: #d8d8e0; width: 14px; margin: -6px 0; border-radius: 7px; }
QSlider::handle:horizontal:hover { background: #38bdf8; }
QLineEdit#code { color: #9fd8ff; font-family: monospace; font-size: 11px; }
QComboBox {
    background-color: #14141a; color: #e2e2e8; border: 1px solid #2a2a34;
    border-radius: 6px; padding: 5px 8px;
}
QComboBox:focus, QComboBox:on { border-color: #38bdf8; }
QComboBox::drop-down { border: none; width: 22px; }
QComboBox::down-arrow { image: none; width: 0px; height: 0px; }
QComboBox QLineEdit { border: none; padding: 0px; background: transparent; }
QComboBox QAbstractItemView {
    background-color: #14141a; color: #e2e2e8; border: 1px solid #38bdf8;
    selection-background-color: #1c2438; selection-color: #38bdf8; outline: 0;
}
QPlainTextEdit {
    background-color: #0b0b10; color: #c8d0d8; border: 1px solid #2a2a34;
    font-family: monospace; font-size: 11px;
}
QGroupBox {
    font-weight: bold; color: #38bdf8; border: 1px solid #2d2d34;
    border-radius: 6px; margin-top: 10px; padding: 10px;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 3px; }
QLabel#title { font-size: 15px; font-weight: bold; color: #ffffff; }
QLabel#key { color: #8a8a9a; }
QLabel#hint { color: #8a8a9a; font-size: 11px; }
QSplitter::handle { background-color: #2a2a34; }
QScrollArea { border: none; }
QScrollBar:vertical { border: none; background: #121217; width: 8px; margin: 0px; }
QScrollBar::handle:vertical { background: #27273a; min-height: 20px; border-radius: 4px; }
QScrollBar::handle:vertical:hover { background: #3f3f5a; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { border: none; background: none; }
QTabWidget::pane { border: 1px solid #2d2d34; border-radius: 6px; top: -1px; }
QTabBar::tab {
    background-color: #16161c; color: #8a8a9a; border: 1px solid #2d2d34; border-bottom: none;
    border-top-left-radius: 6px; border-top-right-radius: 6px; padding: 6px 20px; margin-right: 2px;
    font-weight: 600;
}
QTabBar::tab:hover { color: #d8d8e0; }
QTabBar::tab:selected { background-color: #1c2438; color: #38bdf8; border-color: #38bdf8; }
CommandCard QLabel { background-color: transparent; }
QLabel#cardTitle { font-size: 13px; font-weight: bold; color: #ffffff; }
QLabel#cmd { color: #9fd8ff; font-family: monospace; font-size: 10px; }
"""

LAYER_TOGGLE_QSS = """
QCheckBox {
    color: #9090a0; font-size: 11px; font-weight: 600; spacing: 6px; padding: 5px 11px;
    border-radius: 6px; border: 1px solid #2a2a34; background-color: #14141a;
}
QCheckBox:hover { color: #d8d8e0; border: 1px solid #3d3d4a; background-color: #1a1a24; }
QCheckBox:checked { color: #38bdf8; border: 1px solid #38bdf8; background-color: #1c2438; }
QCheckBox:checked:hover { color: #5ec8ff; border: 1px solid #5ec8ff; background-color: #243048; }
QCheckBox:disabled { color: #4a4a56; border: 1px dashed #2a2a34; background-color: #111116; }
"""


def _apply_control_shadow(widget, active):
    # The widget owns and deletes its effect when it is replaced, so a new one is made every time.
    effect = None
    if active:
        effect = QGraphicsDropShadowEffect(widget)
        effect.setBlurRadius(16)
        effect.setOffset(0, 3)
        effect.setColor(QColor(56, 189, 248, 150))
    widget.setGraphicsEffect(effect)


def make_toggle(text, checked, on_changed=None):
    """Pill style toggle; checked toggles get a blue drop shadow."""
    toggle = QCheckBox(text)
    toggle.setStyleSheet(LAYER_TOGGLE_QSS)
    toggle.setChecked(checked)
    toggle.setCursor(Qt.PointingHandCursor)

    def _on_state(state):
        _apply_control_shadow(toggle, state == Qt.Checked)
        if on_changed is not None:
            on_changed()

    toggle.stateChanged.connect(_on_state)
    _apply_control_shadow(toggle, checked)
    return toggle


class DarkComboBox(QComboBox):
    """QComboBox with a painted drop-down triangle; a styled QComboBox loses the native arrow."""

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor('#38bdf8') if self.underMouse() or self.view().isVisible() else QColor('#8a8a9a'))
        cx, cy = self.width() - 13.0, self.height() / 2.0
        painter.drawPolygon(QPolygonF([QPointF(cx - 4.5, cy - 2.5), QPointF(cx + 4.5, cy - 2.5),
                                       QPointF(cx, cy + 3.0)]))


class ToggleSwitch(QWidget):
    """On/off switch of the launcher node cards (orange while stopping)."""

    clicked = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setFixedSize(46, 24)
        self.setCursor(Qt.PointingHandCursor)
        self.on = False
        self.busy = False

    def set_state(self, on, busy):
        if (on, busy) != (self.on, self.busy):
            self.on, self.busy = on, busy
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#7a4a20') if self.busy else QColor('#1e8f55') if self.on else QColor('#3a3a48'))
        p.drawRoundedRect(QRectF(0, 0, 46, 24), 12, 12)
        p.setBrush(QColor('#ffffff'))
        p.drawEllipse(QRectF(24 if self.on else 2, 2, 20, 20))

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clicked.emit()


class ParamSlider(QWidget):
    """Slider with a spin box for one float value; edited is emitted on user changes only."""

    edited = pyqtSignal(float)

    def __init__(self, low, high, step, decimals, suffix=''):
        super().__init__()
        self.scale = 10 ** decimals
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(round(low * self.scale), round(high * self.scale))
        self.slider.setSingleStep(max(1, round(step * self.scale)))
        self.slider.setPageStep(max(1, round((high - low) * self.scale / 10)))
        self.spin = QDoubleSpinBox()
        self.spin.setRange(low, high)
        self.spin.setDecimals(decimals)
        self.spin.setSingleStep(step)
        self.spin.setSuffix(suffix)
        self.spin.setKeyboardTracking(False)
        self.spin.setFixedWidth(100)
        layout.addWidget(self.slider, 1)
        layout.addWidget(self.spin)
        self.slider.valueChanged.connect(self._from_slider)
        self.spin.valueChanged.connect(self._from_spin)

    def _from_slider(self, position):
        self.spin.blockSignals(True)
        self.spin.setValue(position / self.scale)
        self.spin.blockSignals(False)
        self.edited.emit(self.spin.value())

    def _from_spin(self, value):
        self.slider.blockSignals(True)
        self.slider.setValue(round(value * self.scale))
        self.slider.blockSignals(False)
        self.edited.emit(value)

    def value(self):
        return self.spin.value()

    def set_value(self, value):
        self.spin.blockSignals(True)
        self.slider.blockSignals(True)
        self.spin.setValue(value)
        self.slider.setValue(round(self.spin.value() * self.scale))
        self.spin.blockSignals(False)
        self.slider.blockSignals(False)


class CommandCard(QWidget):
    """One command of the run tab: state bar and text, switch, options and the command line."""

    toggled = pyqtSignal(str)
    selected = pyqtSignal(str)

    def __init__(self, cid, title, description):
        super().__init__()
        self.cid = cid
        self.state = pr.OFF
        self.is_selected = False
        self.option_widgets = []
        self.setCursor(Qt.PointingHandCursor)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 10, 12, 10)
        layout.setSpacing(6)
        head = QHBoxLayout()
        title_label = QLabel(title)
        title_label.setObjectName('cardTitle')
        head.addWidget(title_label)
        head.addSpacing(8)
        self.state_label = QLabel()
        head.addWidget(self.state_label)
        head.addStretch(1)
        self.switch = ToggleSwitch()
        self.switch.clicked.connect(lambda: self.toggled.emit(self.cid))
        head.addWidget(self.switch)
        layout.addLayout(head)
        description_label = QLabel(description)
        description_label.setObjectName('hint')
        layout.addWidget(description_label)
        self.option_rows = QVBoxLayout()
        self.option_rows.setSpacing(6)
        layout.addLayout(self.option_rows)
        self.detail_label = QLabel()
        self.detail_label.setObjectName('hint')
        layout.addWidget(self.detail_label)
        self.command_label = QLabel()
        self.command_label.setObjectName('cmd')
        self.command_label.setWordWrap(True)
        self.command_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.command_label)
        self.set_status(pr.OFF, '', '')

    def add_option(self, widget, label=None, row=0, live=False):
        """live: stays enabled while the command runs (e.g. settings applied to the running node)."""
        while self.option_rows.count() <= row:
            new_row = QHBoxLayout()
            new_row.setSpacing(6)
            self.option_rows.addLayout(new_row)
        target = self.option_rows.itemAt(row).layout()
        key = None
        if label:
            key = QLabel(label)
            key.setObjectName('key')
            target.addWidget(key)
        widget._card_label = key
        target.addWidget(widget)
        if not live:
            self.option_widgets.append(widget)
        return widget

    def finish_options(self):
        for i in range(self.option_rows.count()):
            self.option_rows.itemAt(i).layout().addStretch(1)

    def set_status(self, state, detail, command):
        if state != self.state:
            self.state = state
            self.update()
        self.state_label.setText(STATE_TEXT[state])
        self.state_label.setStyleSheet('color: {}; font-weight: 600;'.format(STATE_COLORS[state]))
        self.switch.set_state(state in (pr.STARTING, pr.RUNNING), state == pr.STOPPING)
        self.detail_label.setText(detail)
        self.detail_label.setVisible(bool(detail))
        if self.command_label.text() != command:
            self.command_label.setText(command)
        for widget in self.option_widgets:
            widget.setEnabled(state not in ACTIVE_STATES)

    def set_selected(self, selected):
        if selected != self.is_selected:
            self.is_selected = selected
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        color = QColor(STATE_COLORS[self.state])
        rect = QRectF(self.rect()).adjusted(1.5, 1.5, -1.5, -1.5)
        p.setPen(QPen(QColor('#38bdf8') if self.is_selected else color, 2.5 if self.is_selected else 1.6))
        p.setBrush(QColor('#1b1b24'))
        p.drawRoundedRect(rect, 10, 10)
        p.setPen(Qt.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(QRectF(rect.left(), rect.top(), 6, rect.height()), 3, 3)

    def mousePressEvent(self, event):
        self.selected.emit(self.cid)
        super().mousePressEvent(event)


def _parts(geom):
    """N x 3 coordinate arrays of the lines, polygon exteriors or points of a shapely geometry."""
    if geom is None or geom.is_empty:
        return []
    kind = geom.geom_type
    if kind.startswith('Multi') or kind == 'GeometryCollection':
        return [part for g in geom.geoms for part in _parts(g)]
    if kind == 'Polygon':
        geom = geom.exterior
    coords = np.asarray(geom.coords, dtype=float)
    if coords.shape[1] == 2:
        coords = np.hstack([coords, np.zeros((len(coords), 1))])
    return [coords]


def _b2_style(type_code, width):
    """B2 Type: hundreds = color (1 yellow, 2 white), ones = pattern (2..4 dashed)."""
    try:
        code = int(float(type_code))
    except (TypeError, ValueError):
        return '#ffffff', width, False
    dashed = code % 10 in (2, 3, 4)
    return ('#f1c40f' if code // 100 == 1 else '#ffffff'), (1.2 if dashed else width), dashed


def _cosmetic_pen(color, width, dashed=False):
    pen = QPen(QColor(color), width)
    pen.setCosmetic(True)
    if dashed:
        pen.setStyle(Qt.DashLine)
    return pen


def _layer_files(shp_dir):
    """LAYERS name -> shapefile; file names may carry a prefix (..._SEC07_2025_a2_link.shp) or an alias."""
    files = {}
    for fname in sorted(os.listdir(shp_dir)):
        stem, ext = os.path.splitext(fname)
        if ext.lower() != '.shp':
            continue
        stem = stem.upper()
        for layer in LAYERS:
            names = (layer[0],) + LAYER_ALIASES.get(layer[0], ())
            if any(stem == n or stem.endswith('_' + n) for n in names):
                files[layer[0]] = os.path.join(shp_dir, fname)
    return files


def shp_utm_bounds(shp_dir):
    """(E min, N min, E max, N max) in UTM52N from the shapefile headers (records are not read), or None."""
    from pyproj import CRS, Transformer  # pylint: disable=import-outside-toplevel
    boxes = []
    for path in _layer_files(shp_dir).values():
        with open(path, 'rb') as f:
            box = struct.unpack('<4d', f.read(100)[36:68])
        if box[2] < box[0] or box[3] < box[1] or box == (0.0, 0.0, 0.0, 0.0):
            continue
        prj = os.path.splitext(path)[0] + '.prj'
        if os.path.isfile(prj):
            with open(prj, encoding='utf-8', errors='replace') as f:
                crs = CRS.from_wkt(f.read())
            if crs.to_epsg() != UTM52N_EPSG:
                box = Transformer.from_crs(crs, UTM52N_EPSG, always_xy=True).transform_bounds(*box)
        boxes.append(box)
    if not boxes:
        return None
    b = np.array(boxes)
    return float(b[:, 0].min()), float(b[:, 1].min()), float(b[:, 2].max()), float(b[:, 3].max())


class ShpMap:
    """HD map shapefile layers in CARLA coordinates.

    proj: OpenDRIVE geoReference proj string of the server map, None if it is UTM52N (the shapefiles).
    """

    def __init__(self, shp_dir, offset=KIAPI_OFFSET, proj=None):
        import geopandas  # pylint: disable=import-outside-toplevel
        frames = {}
        for name, path in _layer_files(shp_dir).items():
            frame = geopandas.read_file(path)
            if frame.crs is not None and frame.crs.to_epsg() != UTM52N_EPSG:
                frame = frame.to_crs(epsg=UTM52N_EPSG)
            frames[name] = frame
        if not frames:
            raise ValueError('no HD map shapefiles in {}'.format(shp_dir))
        crs = next(iter(frames.values())).crs
        self.offset = np.asarray(offset, dtype=float)
        self.transformer = None
        if proj and crs is not None:
            from pyproj import Transformer  # pylint: disable=import-outside-toplevel
            self.transformer = Transformer.from_crs(crs, proj, always_xy=True)
        # name -> [(N x 3 CARLA coordinates, Type attribute or None)]; overview: simplified line layers
        self.layers, self.overview = {}, {}
        for name, frame in frames.items():
            column = next((c for c in TYPE_COLUMNS if c in frame.columns), None)
            types = list(frame[column]) if column else [None] * len(frame)
            self.layers[name] = self._carla_parts(frame.geometry, types)
            if name in OVERVIEW_LAYERS:
                self.overview[name] = self._carla_parts(frame.geometry.simplify(OVERVIEW_TOLERANCE), types)
        links = self.layers.get('A2_LINK', [])
        if links:
            self._p0 = np.vstack([c[:-1] for c, _ in links if len(c) > 1])
            self._p1 = np.vstack([c[1:] for c, _ in links if len(c) > 1])
            self._d = self._p1[:, :2] - self._p0[:, :2]
            self._len2 = np.maximum(np.einsum('ij,ij->i', self._d, self._d), 1e-12)
        else:
            self._p0 = None
        boxes = np.array([(c[:, 0].min(), c[:, 1].min(), c[:, 0].max(), c[:, 1].max())
                          for parts in self.layers.values() for c, _ in parts])
        self.rect = (boxes[:, 0].min(), boxes[:, 1].min(), boxes[:, 2].max(), boxes[:, 3].max())

    def _carla_parts(self, geoms, types):
        return [(self.to_carla(part), kind) for geom, kind in zip(geoms, types) for part in _parts(geom)]

    def to_carla(self, coords):
        e, n = coords[:, 0], coords[:, 1]
        if self.transformer is not None:
            e, n = self.transformer.transform(e, n)
        return np.column_stack([np.asarray(e) - self.offset[0], -(np.asarray(n) - self.offset[1]),
                                coords[:, 2] - self.offset[2]])

    def bounds(self):
        """(xmin, ymin, xmax, ymax) in CARLA coordinates."""
        return self.rect

    def nearest_link(self, x, y):
        """Nearest point on an A2_LINK lane centre line: (x, y, z, yaw [deg], distance) or None."""
        if self._p0 is None:
            return None
        p = np.array([x, y])
        t = np.clip(np.einsum('ij,ij->i', p - self._p0[:, :2], self._d) / self._len2, 0.0, 1.0)
        q = self._p0[:, :2] + t[:, None] * self._d
        dist2 = np.einsum('ij,ij->i', q - p, q - p)
        i = int(np.argmin(dist2))
        z = self._p0[i, 2] + t[i] * (self._p1[i, 2] - self._p0[i, 2])
        yaw = math.degrees(math.atan2(self._d[i, 1], self._d[i, 0]))
        return float(q[i, 0]), float(q[i, 1]), float(z), yaw, math.sqrt(dist2[i])


def _drawables(layers):
    """(name -> [(pen, QPainterPath in CARLA coordinates)], name -> (color, [(x, y)]) for point layers)."""
    paths, points = {}, {}
    for name, _, kind, color, width, dashed, _ in LAYERS:
        parts = layers.get(name)
        if not parts:
            continue
        if kind == 'point' or all(len(c) == 1 for c, _ in parts):
            points[name] = (color, [(float(c[0, 0]), float(c[0, 1])) for c, _ in parts])
            continue
        groups = {}
        for coords, type_code in parts:
            style = _b2_style(type_code, width) if name == 'B2_SURFACELINEMARK' else (color, width, dashed)
            path = groups.setdefault(style, QPainterPath())
            path.moveTo(coords[0, 0], coords[0, 1])
            for x, y in coords[1:, :2]:
                path.lineTo(x, y)
        paths[name] = [(_cosmetic_pen(*style), path) for style, path in groups.items()]
    return paths, points


class LoadedMap:
    """A ShpMap with its drawables: full detail and the simplified overview (no point layers)."""

    def __init__(self, shp):
        self.shp = shp
        self.full = _drawables(shp.layers)
        self.overview = (_drawables(shp.overview)[0], {})


class MapLoader(threading.Thread):
    """Loads the other maps in view off the GUI thread (QPainterPath and QPen are reentrant)."""

    def __init__(self):
        super().__init__(daemon=True)
        self.requests = queue.Queue()
        self.results = queue.Queue()

    def run(self):
        while True:
            index, path, offset, proj, generation = self.requests.get()
            try:
                self.results.put((index, generation, LoadedMap(ShpMap(path, offset, proj)), None))
            except Exception as e:  # pylint: disable=broad-except
                self.results.put((index, generation, None, e))


def _same_transform(a, b, tol=1e-3):
    return (a.location.distance(b.location) < tol
            and all(abs((getattr(a.rotation, k) - getattr(b.rotation, k) + 180.0) % 360.0 - 180.0) < tol
                    for k in ('pitch', 'yaw', 'roll')))


class CarlaWorker(threading.Thread):
    """Runs every CARLA call off the GUI thread; requests and events go through two queues."""

    EGO_PERIOD = 0.5

    def __init__(self, timeout, role_name, tm_port=8000):
        super().__init__(daemon=True)
        self.timeout = timeout
        self.role_name = role_name
        self.tm_port = tm_port
        self.requests = queue.Queue()
        self.events = queue.Queue()
        self.carla = None
        self.client = None
        self.world = None
        self.traffic = None
        self._world_id = None
        self._last_frame = None
        self._last_frame_time = 0.0
        self._spectator_poses = []  # poses set by spectator_move, oldest first, after the pose it started from
        self.ticking = False
        self._weather_lock = threading.Lock()
        self._weather_target = None
        self._traffic_poll = 0

    def request(self, *req):
        self.requests.put(req)

    def set_weather(self, values):
        """Only the latest values are sent: a fast time flow or a dragged slider does not pile up requests."""
        with self._weather_lock:
            pending = self._weather_target is not None
            self._weather_target = dict(values)
        if not pending:
            self.request('weather_set')

    def run(self):
        next_poll = 0.0
        while True:
            wait = max(0.0, next_poll - time.monotonic()) if self.world is not None else self.EGO_PERIOD
            try:
                req = self.requests.get(timeout=wait)
            except queue.Empty:
                req = None
            if req is not None and req[0] == 'stop':
                return
            try:
                if req is not None:
                    getattr(self, '_do_' + req[0])(*req[1:])
            except Exception as e:  # pylint: disable=broad-except
                if req is not None and req[0] == 'connect':
                    self._disconnect()
                self.events.put(('error', 'CARLA 오류: {}'.format(e)))
            if self.world is not None and time.monotonic() >= next_poll:
                next_poll = time.monotonic() + self.EGO_PERIOD
                try:
                    self._poll()
                except RuntimeError as e:
                    self._disconnect()
                    self.events.put(('error', 'CARLA 연결 끊김: {}'.format(e)))

    def _disconnect(self):
        self.world = None
        self.traffic = None
        self.events.put(('disconnected',))

    def _do_connect(self, host, port):
        self.world = None
        self.traffic = None
        self.events.put(('status', '{}:{} 연결 중'.format(host, port)))
        if self.carla is None:
            try:
                import carla  # pylint: disable=import-outside-toplevel
            except ImportError:
                from kiapi_carla_bridge.carla_010.client_compat import INSTALL_HINT
                self.events.put(('error', 'carla Python 패키지가 없습니다: {}'.format(INSTALL_HINT)))
                self.events.put(('disconnected',))
                return
            self.carla = carla
        from kiapi_carla_bridge.carla_010.client_compat import is_ue5_client, INSTALL_HINT
        client = self.carla.Client(host, port)
        client.set_timeout(self.timeout)
        version = client.get_client_version()
        if not is_ue5_client(version):
            self.events.put(('error', 'carla 클라이언트 {}는 UE5 서버(0.10/1.x)와 통신할 수 없습니다: {}'.format(
                version, INSTALL_HINT)))
            self.events.put(('disconnected',))
            return
        server_version = client.get_server_version()
        self.client = client
        self._load_world(client.get_world(), '{}:{}'.format(host, port), server_version)

    def _load_world(self, world, address, server_version):
        self.events.put(('status', '맵 불러오는 중 ({})'.format(address)))
        carla_map = world.get_map()
        spawn_points = [(t.location.x, t.location.y, t.location.z, t.rotation.roll, t.rotation.pitch,
                         t.rotation.yaw) for t in carla_map.get_spawn_points()]
        geo, geo_error = None, None
        try:
            from kiapi_carla_bridge.geo import load_opendrive_georeference  # pylint: disable=import-outside-toplevel
            georef = load_opendrive_georeference(carla_map.to_opendrive())
            geo = (georef.proj, tuple(float(v) for v in georef.offset))
        except (ImportError, ValueError) as e:
            geo_error = str(e)
        blueprints = sorted(bp.id for bp in world.get_blueprint_library().filter('vehicle.*'))
        walker_blueprints = sorted(bp.id for bp in world.get_blueprint_library().filter('walker.pedestrian.*'))
        presets = {name: tw.weather_to_dict(getattr(self.carla.WeatherParameters, name))
                   for name in tw.PRESETS if hasattr(self.carla.WeatherParameters, name)}
        self.world = world
        self._world_id = world.id
        self._last_frame = None
        from kiapi_carla_bridge.carla_010.bridge.traffic import Traffic  # pylint: disable=import-outside-toplevel
        # Defer get_trafficmanager so the bridge can become TM-Server when it starts after the GUI.
        self.traffic = Traffic(self.client, world, tm_port=self.tm_port, owns_tick=False,
                               ego_role_name=self.role_name, connect_tm=False)
        self.events.put(('connected', {
            'address': address, 'version': server_version, 'map': carla_map.name.split('/')[-1],
            'spawn_points': spawn_points, 'geo': geo, 'geo_error': geo_error, 'blueprints': blueprints,
            'walker_blueprints': walker_blueprints, 'tm_port': self.traffic.tm_port,
            'sync': world.get_settings().synchronous_mode, 'weather': tw.weather_to_dict(world.get_weather()),
            'weather_enabled': world.is_weather_enabled() if hasattr(world, 'is_weather_enabled') else True,
            'presets': presets}))
        self._emit_traffic_list()

    def _poll(self):
        snapshot = self.world.get_snapshot()
        if snapshot.id != self._world_id:
            self.events.put(('status', '서버 맵이 바뀌어 다시 불러옵니다'))
            self._load_world(self.client.get_world(), 'server', self.client.get_server_version())
            return
        now = time.monotonic()
        if snapshot.frame != self._last_frame:
            self._last_frame, self._last_frame_time = snapshot.frame, now
        self.ticking = now - self._last_frame_time < 2.0
        # If the GUI already attached as TM-Server (traffic used before bridge), enable TM sync
        # once the world becomes synchronous. Skip when tm is still lazy (bridge should own TM).
        if self.traffic is not None and self.traffic.tm is not None:
            self.traffic.ensure_tm_sync()
        actors = [a for a in self.world.get_actors().filter('vehicle.*')
                  if a.attributes.get('role_name') == self.role_name]
        ego = None
        if actors:
            actor = max(actors, key=lambda a: a.id)
            tf = actor.get_transform()
            bb = actor.bounding_box
            try:
                light_state = int(actor.get_light_state())
            except RuntimeError:
                light_state = 0
            ego = {'id': actor.id, 'type_id': actor.type_id,
                   'pose': dict(zip(POSE_KEYS, (tf.location.x, tf.location.y, tf.location.z, tf.rotation.roll,
                                                tf.rotation.pitch, tf.rotation.yaw))),
                   'extent': (bb.extent.x, bb.extent.y, bb.location.x),
                   'light_state': light_state}
        self.events.put(('ego', ego, len(actors), self.ticking))
        self._traffic_poll += 1
        if self._traffic_poll % 4 == 0:  # ~2 s with EGO_PERIOD 0.5
            self._emit_traffic_list(quiet=True)

    def _emit_traffic_list(self, quiet=False):
        if self.traffic is None:
            return
        info = self.traffic.list_npc(self.role_name)
        info['quiet'] = quiet
        info['ticking'] = self.ticking
        self.events.put(('traffic', info))

    def _traffic_or_error(self):
        if self.traffic is None:
            self.events.put(('error', 'Traffic Manager에 연결되어 있지 않습니다'))
            return None
        return self.traffic

    def _do_traffic_list(self):
        self._emit_traffic_list()

    def _do_traffic_set_counts(self, num_vehicles, num_walkers, behavior):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        exclude = None
        actors = [a for a in self.world.get_actors().filter('vehicle.*')
                  if a.attributes.get('role_name') == self.role_name]
        if actors:
            exclude = max(actors, key=lambda a: a.id).get_location()
        info = traffic.set_counts(num_vehicles, num_walkers, exclude, behavior, self.role_name)
        if behavior:
            traffic.apply_behavior_global(behavior)
        info['quiet'] = False
        info['ticking'] = self.ticking
        self.events.put(('traffic', info))
        self.events.put(('ok', 'NPC 수: 차량 {} · 보행자 {}{}'.format(
            info['num_vehicles'], info['num_walkers'],
            '' if self.ticking else ' (world tick 후 적용)')))

    def _do_traffic_clear(self):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        traffic.clear_all_npcs(self.role_name)
        self._emit_traffic_list()
        self.events.put(('ok', 'NPC를 모두 제거했습니다{}'.format(
            '' if self.ticking else ' (world tick 후 적용)')))

    def _do_traffic_apply_global(self, settings):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        n = traffic.apply_behavior_global(settings)
        speed = settings.get('speed_kmh', tc.SPEED_KMH_DEFAULT)
        self.events.put(('ok', '전역 행동 적용 (차량 {}대, 목표 {:.0f} km/h, 차간 {:.1f} m){}'.format(
            n, speed, settings.get('distance', 0.0),
            '' if self.ticking else ' · world tick 후 반영')))

    def _do_traffic_apply_actor(self, actor_id, settings):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        traffic.apply_behavior_actor(actor_id, settings)
        self.events.put(('ok', '차량 {}에 행동 적용 (목표 {:.0f} km/h, 차간 {:.1f} m){}'.format(
            actor_id, settings.get('speed_kmh', tc.SPEED_KMH_DEFAULT), settings.get('distance', 0.0),
            '' if self.ticking else ' · world tick 후 반영')))

    def _do_traffic_destroy(self, vehicle_ids, walker_ids, controller_ids):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        traffic.destroy_actors(vehicle_ids, walker_ids, controller_ids)
        self._emit_traffic_list()
        self.events.put(('ok', '선택한 NPC를 제거했습니다'))

    def _do_traffic_spawn_vehicle(self, pose, blueprint_id, settings, autopilot):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        actor_id = traffic.spawn_vehicle_at(pose, blueprint_id or None, settings, autopilot)
        self._emit_traffic_list()
        self.events.put(('ok', 'NPC 차량 id {} 스폰{}'.format(
            actor_id, '' if self.ticking else ' (world tick 후 나타남)')))

    def _do_traffic_spawn_walker(self, pose, blueprint_id, dest):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        actor_id = traffic.spawn_walker_at(pose, blueprint_id or None, dest)
        self._emit_traffic_list()
        self.events.put(('ok', 'NPC 보행자 id {} 스폰{}'.format(
            actor_id, '' if self.ticking else ' (world tick 후 나타남)')))

    def _do_ego_autopilot(self, enabled):
        if self.world is None or self.traffic is None:
            self.events.put(('error', '서버에 연결되어 있지 않습니다'))
            return
        ego = None
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') == self.role_name:
                ego = actor
                break
        if ego is None:
            self.events.put(('error', "role_name '{}' ego 차량이 없습니다".format(self.role_name)))
            return
        self.traffic.set_autopilot(ego.id, enabled)
        self.events.put(('ego_autopilot', enabled, ego.id))

    def _do_traffic_set_autopilot(self, actor_id, enabled):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        traffic.set_autopilot(actor_id, enabled)
        self.events.put(('ok', '차량 {} autopilot {}'.format(actor_id, 'ON' if enabled else 'OFF')))

    def _do_traffic_force_lane_change(self, actor_id, left):
        traffic = self._traffic_or_error()
        if traffic is None:
            return
        traffic.force_lane_change(actor_id, left)
        self.events.put(('ok', '차량 {} 강제 차선변경 ({})'.format(actor_id, '왼쪽' if left else '오른쪽')))

    def _transform(self, pose):
        return self.carla.Transform(self.carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                                    self.carla.Rotation(roll=pose['roll'], pitch=pose['pitch'], yaw=pose['yaw']))

    def _do_teleport(self, actor_id, pose):
        actor = self.world.get_actor(actor_id) if self.world is not None else None
        if actor is None:
            self.events.put(('error', '차량 {}를 찾을 수 없습니다'.format(actor_id)))
            return
        actor.set_transform(self._transform(pose))
        actor.set_target_velocity(self.carla.Vector3D())
        actor.set_target_angular_velocity(self.carla.Vector3D())
        self.events.put(('ok', '{} (id {}) 순간이동{}'.format(
            actor.type_id, actor_id, '' if self.ticking else ', world tick 후 적용')))

    def _do_spawn(self, role_name, blueprint_filter, pose):
        if self.world is None:
            return
        existing = [a.id for a in self.world.get_actors().filter('vehicle.*')
                    if a.attributes.get('role_name') == role_name]
        if existing:
            self.events.put(('error', "role_name '{}' 차량이 이미 있습니다 (id {})".format(role_name, existing[0])))
            return
        blueprints = self.world.get_blueprint_library().filter(blueprint_filter)
        if not blueprints:
            self.events.put(('error', "'{}'에 맞는 차량 blueprint가 없습니다".format(blueprint_filter)))
            return
        blueprint = blueprints[0]
        if blueprint.has_attribute('role_name'):
            blueprint.set_attribute('role_name', role_name)
        actor = self.world.try_spawn_actor(blueprint, self._transform(pose))
        if actor is None:
            self.events.put(('error', '{} 스폰 실패 (자리가 막혔거나 이 서버에서 스폰되지 않는 blueprint)'.format(
                blueprint.id)))
            return
        self.events.put(('ok', "{} (id {})를 '{}'로 스폰, 브리지는 operation_mode:=attach로 실행{}".format(
            actor.type_id, actor.id, role_name, '' if self.ticking else ' (world tick 후 나타남)')))

    def _do_spectator_move(self, forward, right, up, yaw, pitch):
        """Move the spectator from its current pose: forward/right along its heading, up along world z."""
        if self.world is None:
            return
        spectator = self.world.get_spectator()
        tf = spectator.get_transform()
        # get_transform() reads the last tick's snapshot, so the latest presses may not be visible yet: while the
        # read pose is one this worker set (or started from), continue from the last commanded pose
        if any(_same_transform(tf, p) for p in self._spectator_poses):
            tf = self._spectator_poses[-1]
        else:
            self._spectator_poses = [tf]
        heading = math.radians(tf.rotation.yaw)
        location = self.carla.Location(
            x=tf.location.x + forward * math.cos(heading) - right * math.sin(heading),
            y=tf.location.y + forward * math.sin(heading) + right * math.cos(heading),
            z=tf.location.z + up)
        rotation = self.carla.Rotation(
            pitch=max(-SPECTATOR_PITCH_LIMIT, min(SPECTATOR_PITCH_LIMIT, tf.rotation.pitch + pitch)),
            yaw=tf.rotation.yaw + yaw)
        commanded = self.carla.Transform(location, rotation)
        spectator.set_transform(commanded)
        self._spectator_poses = self._spectator_poses[-31:] + [commanded]
        self.events.put(('spectator', {'x': location.x, 'y': location.y, 'z': location.z,
                                       'yaw': rotation.yaw, 'pitch': rotation.pitch}))

    def _do_weather_set(self):
        with self._weather_lock:
            values, self._weather_target = self._weather_target, None
        if values is None or self.world is None:
            return
        try:
            weather = self.world.get_weather()
            for key, value in values.items():
                setattr(weather, key, value)
            self.world.set_weather(weather)
        except RuntimeError as e:
            self.events.put(('weather_error', str(e)))
            raise
        self.events.put(('weather', None, 'set'))

    def _do_weather_get(self):
        if self.world is not None:
            self.events.put(('weather', tw.weather_to_dict(self.world.get_weather()), 'get'))

    def _ego_actor(self):
        if self.world is None:
            return None
        actors = [a for a in self.world.get_actors().filter('vehicle.*')
                  if a.attributes.get('role_name') == self.role_name]
        if not actors:
            return None
        return max(actors, key=lambda a: a.id)

    def _do_lights_get(self):
        actor = self._ego_actor()
        if actor is None:
            self.events.put(('error', "role_name '{}' 차량이 없습니다".format(self.role_name)))
            return
        self.events.put(('lights', int(actor.get_light_state()), actor.type_id))

    def _do_lights_set(self, mask):
        actor = self._ego_actor()
        if actor is None:
            self.events.put(('error', "role_name '{}' 차량이 없습니다".format(self.role_name)))
            return
        actor.set_light_state(self.carla.VehicleLightState(int(mask)))
        actual = int(actor.get_light_state())
        self.events.put(('lights', actual, actor.type_id))
        self.events.put(('ok', '차량 라이트 {} 적용{}'.format(
            format_light_state(actual),
            '' if self.ticking else ' (world tick 후 화면에 반영)')))

    def _do_ground(self, pose_id, x, y, z_guess):
        if self.world is None:
            return
        hit = self.world.ground_projection(self.carla.Location(x=x, y=y, z=z_guess + 5.0), 20.0)
        bad = {getattr(self.carla.CityObjectLabel, n) for n in NON_GROUND_LABELS
               if hasattr(self.carla.CityObjectLabel, n)}
        if hit is None or hit.label in bad:
            self.events.put(('ground', pose_id, None, None if hit is None else str(hit.label)))
        else:
            self.events.put(('ground', pose_id, hit.location.z, str(hit.label)))


class MapCanvas(QWidget):
    """QPainter map in CARLA coordinates: x right, y down (north up)."""

    def __init__(self, win):
        super().__init__()
        self.win = win
        self.zoom = 1.0
        self.center = QPointF(0.0, 0.0)
        self.cursor_world = None
        self.hover_spawn = None
        self._pan_last = None
        self._drag_start = None
        self._drag_end = None
        self.setMouseTracking(True)
        self.setMinimumSize(480, 360)

    # ------------------------------------------------------------------ view

    def to_screen(self, x, y):
        return QPointF(self.width() / 2.0 + (x - self.center.x()) * self.zoom,
                       self.height() / 2.0 + (y - self.center.y()) * self.zoom)

    def to_world(self, pos):
        return QPointF(self.center.x() + (pos.x() - self.width() / 2.0) / self.zoom,
                       self.center.y() + (pos.y() - self.height() / 2.0) / self.zoom)

    def fit(self, xmin, ymin, xmax, ymax, margin=20.0):
        self.zoom = min(max(min(self.width() / (xmax - xmin + 2 * margin),
                                self.height() / (ymax - ymin + 2 * margin)), MIN_ZOOM), MAX_ZOOM)
        self.center = QPointF((xmin + xmax) / 2.0, (ymin + ymax) / 2.0)
        self.update()

    def center_on(self, x, y, zoom=None):
        self.center = QPointF(x, y)
        if zoom is not None:
            self.zoom = zoom
        self.update()

    # ------------------------------------------------------------------ mouse

    def mousePressEvent(self, event):
        if event.button() in (Qt.RightButton, Qt.MiddleButton):
            self._pan_last = event.pos()
            self.win.toggles['follow'].setChecked(False)
            self.setCursor(Qt.ClosedHandCursor)
        elif event.button() == Qt.LeftButton:
            if self.win.manual_mode():
                self._drag_start = (self.to_world(event.pos()), QPointF(event.pos()))
                self._drag_end = None
                self.win.manual_pose(self._drag_start[0], None, final=False)
            elif self.hover_spawn is not None:
                self.win.pick_spawn_point(self.hover_spawn)
            else:
                self.win.log('커서 근처({:.0f} px)에 스폰 포인트가 없습니다'.format(PICK_RADIUS_PX), 'warn')

    def mouseMoveEvent(self, event):
        pos = QPointF(event.pos())
        self.cursor_world = self.to_world(pos)
        if self._pan_last is not None:
            delta = pos - QPointF(self._pan_last)
            self._pan_last = event.pos()
            self.center -= delta / self.zoom
        elif self._drag_start is not None:
            start_world, start_screen = self._drag_start
            dragged = math.hypot(pos.x() - start_screen.x(), pos.y() - start_screen.y()) >= DRAG_MIN_PX
            self._drag_end = self.cursor_world if dragged else None
            self.win.manual_pose(start_world, self._drag_end, final=False)
        else:
            self._update_hover(pos)
        self.update()

    def mouseReleaseEvent(self, event):
        if event.button() in (Qt.RightButton, Qt.MiddleButton) and self._pan_last is not None:
            self._pan_last = None
            self.unsetCursor()
        elif event.button() == Qt.LeftButton and self._drag_start is not None:
            start_world = self._drag_start[0]
            end = self._drag_end
            self._drag_start = self._drag_end = None
            self.win.manual_pose(start_world, end, final=True)
        self.update()

    def wheelEvent(self, event):
        pos = QPointF(event.pos())
        anchor = self.to_world(pos)
        factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        self.zoom = min(max(self.zoom * factor, MIN_ZOOM), MAX_ZOOM)
        self.center = QPointF(anchor.x() - (pos.x() - self.width() / 2.0) / self.zoom,
                              anchor.y() - (pos.y() - self.height() / 2.0) / self.zoom)
        self.update()

    def leaveEvent(self, event):
        super().leaveEvent(event)
        self.cursor_world = None
        self.hover_spawn = None
        self.update()

    def _update_hover(self, pos):
        self.hover_spawn = None
        if not self.win.spawn_points or not self.win.toggles['spawn'].isChecked() or self.win.manual_mode():
            self.unsetCursor()
            return
        best = PICK_RADIUS_PX
        for i, sp in enumerate(self.win.spawn_points):
            s = self.to_screen(sp[0], sp[1])
            d = math.hypot(s.x() - pos.x(), s.y() - pos.y())
            if d <= best:
                best, self.hover_spawn = d, i
        if self.hover_spawn is None:
            self.unsetCursor()
        else:
            self.setCursor(Qt.PointingHandCursor)

    # ------------------------------------------------------------------ paint

    def paintEvent(self, _event):
        painter = QPainter(self)
        try:
            self._paint(painter)
        finally:
            painter.end()

    def _paint(self, p):
        win = self.win
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), COLOR_MAP_BG)
        if win.toggles['grid'].isChecked():
            self._draw_grid(p)

        p.save()
        p.translate(self.width() / 2.0, self.height() / 2.0)
        p.scale(self.zoom, self.zoom)
        p.translate(-self.center.x(), -self.center.y())
        p.setBrush(Qt.NoBrush)
        shown = [m.overview if self.zoom < OVERVIEW_ZOOM else m.full for m in win.shown_maps()]
        for paths, _ in shown:
            for name, pens in paths.items():
                if win.toggles[name].isChecked():
                    for pen, path in pens:
                        p.setPen(pen)
                        p.drawPath(path)
        p.restore()

        area = QRectF(self.rect()).adjusted(-5, -5, 5, 5)
        for _, layer_points in shown:
            for name, (color, points) in layer_points.items():
                if win.toggles[name].isChecked():
                    p.setPen(Qt.NoPen)
                    p.setBrush(QColor(color))
                    for x, y in points:
                        s = self.to_screen(x, y)
                        if area.contains(s):
                            p.drawRect(QRectF(s.x() - 2.5, s.y() - 2.5, 5.0, 5.0))
        self._draw_pending_maps(p)

        if win.toggles['spawn'].isChecked():
            self._draw_spawn_points(p)
        if win.pose is not None:
            self._draw_vehicle(p, win.pose, win.extent, COLOR_POSE, 110, beam=False)
        if win.ego is not None:
            self._draw_vehicle(p, win.ego['pose'], win.extent, COLOR_EGO, 220, beam=True)
        if self._drag_start is not None and self._drag_end is not None:
            pen = QPen(COLOR_HOVER, 1.5, Qt.DashLine)
            p.setPen(pen)
            p.drawLine(self.to_screen(self._drag_start[0].x(), self._drag_start[0].y()),
                       self.to_screen(self._drag_end.x(), self._drag_end.y()))
        if self.hover_spawn is not None and self.hover_spawn < len(win.spawn_points):
            self._draw_spawn_hover(p, self.hover_spawn)

        self._draw_overlay_info(p)
        self._draw_scale(p)

    def _draw_grid(self, p):
        cell = next((c for c in GRID_CELLS if c * self.zoom >= GRID_MIN_PX), GRID_CELLS[-1])
        top_left = self.to_world(QPointF(0, 0))
        bottom_right = self.to_world(QPointF(self.width(), self.height()))
        grid_pen = QPen(QColor('#1a1a22'), 1)
        p.setFont(QFont('Segoe UI', 7))
        x = math.floor(top_left.x() / cell) * cell
        while x <= bottom_right.x():
            s = self.to_screen(x, 0.0).x()
            p.setPen(grid_pen)
            p.drawLine(QPointF(s, 0), QPointF(s, self.height()))
            p.setPen(QColor('#454555'))
            p.drawText(QPointF(s + 3, 12), 'X:{:.0f}m'.format(x))
            x += cell
        y = math.floor(top_left.y() / cell) * cell
        while y <= bottom_right.y():
            s = self.to_screen(0.0, y).y()
            p.setPen(grid_pen)
            p.drawLine(QPointF(0, s), QPointF(self.width(), s))
            p.setPen(QColor('#454555'))
            p.drawText(QPointF(5, s - 2), 'Y:{:.0f}m'.format(y))
            y += cell

    def _draw_pending_maps(self, p):
        win = self.win
        p.setFont(QFont('Segoe UI', 8))
        p.setBrush(Qt.NoBrush)
        for i in win.pending_maps():
            r = win.map_rects[i]
            rect = QRectF(self.to_screen(r[0], r[1]), self.to_screen(r[2], r[3])).normalized()
            p.setPen(QPen(COLOR_MAP_PENDING, 1, Qt.DashLine))
            p.drawRect(rect)
            p.setPen(COLOR_MAP_PENDING)
            p.drawText(rect.adjusted(4, 2, -4, -2), Qt.AlignLeft | Qt.AlignTop,
                       ('불러오는 중 · ' if i == win.loading else '') + win.maps[i][0])

    def _draw_spawn_points(self, p):
        numbers = self.win.toggles['spawn_numbers'].isChecked() and self.zoom >= SPAWN_NUMBER_MIN_ZOOM
        area = QRectF(self.rect()).adjusted(-20, -20, 20, 20)
        p.setFont(QFont('Segoe UI', 7))
        for i, sp in enumerate(self.win.spawn_points):
            s = self.to_screen(sp[0], sp[1])
            if not area.contains(s):
                continue
            yaw = math.radians(sp[5])
            p.setPen(QPen(COLOR_SPAWN, 1.5))
            p.setBrush(COLOR_SPAWN)
            p.drawEllipse(s, 2.5, 2.5)
            p.drawLine(s, s + QPointF(math.cos(yaw), math.sin(yaw)) * 11.0)
            if numbers:
                p.setPen(QColor('#7fd8a0'))
                p.drawText(s + QPointF(5, -4), str(i))

    def _draw_spawn_hover(self, p, i):
        sp = self.win.spawn_points[i]
        s = self.to_screen(sp[0], sp[1])
        p.setPen(QPen(COLOR_HOVER, 2))
        p.setBrush(QColor(241, 196, 15, 60))
        p.drawEllipse(s, 7.0, 7.0)
        p.setFont(QFont('Segoe UI', 8, QFont.Bold))
        p.drawText(s + QPointF(10, -6), '스폰 포인트 {}'.format(i))
        p.setFont(QFont('Segoe UI', 7))
        p.setPen(QColor('#ffffff'))
        p.drawText(s + QPointF(10, 7), 'x {:.1f}  y {:.1f}  yaw {:.1f}°'.format(sp[0], sp[1], sp[5]))

    def _draw_vehicle(self, p, pose, extent, color, alpha, beam):
        ex, ey, cx = extent
        s = self.to_screen(pose['x'], pose['y'])
        p.save()
        p.translate(s)
        p.rotate(pose['yaw'])
        p.scale(self.zoom, self.zoom)
        front = cx + ex
        if beam:
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor(254, 241, 96, 35)))
            p.drawPolygon(QPolygonF([QPointF(front, -ey), QPointF(front + 8.0, -ey - 2.5),
                                     QPointF(front + 8.0, ey + 2.5), QPointF(front, ey)]))
        p.setPen(_cosmetic_pen(color, 2))
        p.setBrush(QBrush(QColor(color.red(), color.green(), color.blue(), alpha)))
        p.drawRect(QRectF(cx - ex, -ey, 2 * ex, 2 * ey))
        p.setPen(_cosmetic_pen('#ffffff', 2))
        p.drawLine(QPointF(front, 0.0), QPointF(front + 1.0, 0.0))
        p.restore()
        if 2 * ex * self.zoom < 14.0:
            # Too small to see at this zoom: add a fixed size marker with the heading.
            p.save()
            p.translate(s)
            p.rotate(pose['yaw'])
            p.setPen(QPen(color, 2))
            p.setBrush(color)
            p.drawEllipse(QPointF(0, 0), 4.0, 4.0)
            p.drawLine(QPointF(0, 0), QPointF(18.0, 0))
            p.restore()

    def _draw_overlay_info(self, p):
        win = self.win
        lines = []
        if self.cursor_world is not None:
            lines.append(('#ffffff', '커서   X {:.2f}  Y {:.2f}'.format(self.cursor_world.x(), self.cursor_world.y())))
        if win.pose is not None:
            pose = win.pose
            lines.append(('#ffff00', win.pose_source))
            lines.append(('#ffffff', '포즈   X {:.2f}  Y {:.2f}  Z {:.2f}  yaw {:.1f}°'.format(
                pose['x'], pose['y'], pose['z'], pose['yaw'])))
        else:
            lines.append(('#8a8a9a', '포즈 없음: 스폰 포인트를 고르거나 수동 포즈를 찍으세요'))
        if win.ego is not None:
            ego = win.ego['pose']
            lines.append(('#5dade2', 'EGO   X {:.2f}  Y {:.2f}  yaw {:.1f}°'.format(ego['x'], ego['y'], ego['yaw'])))
        elif win.connected:
            lines.append(('#8a8a9a', "EGO   '{}' 없음".format(win.role_name())))
        line_h = 18
        box_w = 330
        box_h = 34 + len(lines) * line_h
        box_x = self.width() - box_w - 10
        box_y = self.height() - box_h - 10
        p.setPen(QPen(QColor('#2d2d34'), 1))
        p.setBrush(QBrush(QColor(30, 30, 36, 220)))
        p.drawRect(box_x, box_y, box_w, box_h)
        p.setPen(QColor('#ffffff'))
        p.setFont(QFont('Segoe UI', 9, QFont.Bold))
        p.drawText(box_x + 10, box_y + 20, 'CARLA · {}'.format(win.map_name or '오프라인'))
        p.setFont(QFont('Segoe UI', 8))
        y = box_y + 20 + line_h
        for color, text in lines:
            p.setPen(QColor(color))
            p.drawText(box_x + 10, y, text)
            y += line_h

    def _draw_scale(self, p):
        length = 1.0
        for candidate in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000):
            length = candidate
            if candidate * self.zoom >= 40:
                break
        bar = int(length * self.zoom)
        p.setPen(QPen(QColor('#2d2d34'), 1))
        p.setBrush(QBrush(QColor(30, 30, 36, 220)))
        p.drawRect(10, self.height() - 50, max(150, bar + 60), 40)
        p.setPen(QColor('#ffffff'))
        p.setFont(QFont('Segoe UI', 8, QFont.Bold))
        p.drawText(20, self.height() - 35, 'Zoom: {:.{}f} pix/m'.format(self.zoom, 2 if self.zoom >= 0.1 else 4))
        p.setPen(QPen(COLOR_SPAWN, 2))
        p.drawLine(20, self.height() - 20, 20 + bar, self.height() - 20)
        p.setPen(QColor('#ffffff'))
        p.setFont(QFont('Segoe UI', 7))
        text = '{}km'.format(length // 1000) if length >= 1000 else '{}m'.format(length)
        p.drawText(20 + bar + 5, self.height() - 17, text)


class SpawnPoseWindow(QMainWindow):

    def __init__(self, shp_map, args, maps, map_index):
        super().__init__()
        self.args = args
        # maps: [(label, directory)]; the selected one (map_index) is always loaded, the others in view only
        # with "화면 안 모든 HD 맵" (extra: index -> LoadedMap, loaded by MapLoader one at a time).
        self.maps = maps
        self.map_index = map_index
        self.primary = LoadedMap(shp_map)
        self.extra = {}
        self.loading = None
        self.failed = set()
        self.generation = 0
        self.georef = None
        self.map_utm = [shp_utm_bounds(path) for _, path in maps]
        self.map_rects = []
        self._update_map_rects()
        self.loader = MapLoader()
        self.loader.start()
        self.worker = CarlaWorker(args.timeout, args.role_name, getattr(args, 'tm_port', 8000))
        self.worker.start()

        self.connected = False
        self.map_name = ''
        self.spawn_points = []
        self.pose = None
        self.pose_source = ''
        self.pose_id = 0
        self.ego = None
        self.extent = DEFAULT_EXTENT
        self.pose_spawn_index = None
        self.toggles = {}
        self.traffic_vehicles = []
        self.traffic_walkers = []
        self.traffic_behavior = {}
        self.traffic_npc_bps = {'vehicle': [], 'walker': []}
        self.runner = pr.ProcessRunner({cid: spec for cid, _, _, spec in COMMANDS})
        self.cards = {}
        self.run_options = {}
        # config/010/<vehicle>/<param>.yaml for the run-tab vehicle + param combos
        self.bridge_vehicles = list_bridge_vehicles()
        # Bridge card mode selections of the vehicle config (BRIDGE_MODE_OPTIONS keys and vehicle_id)
        self.mode_defaults = dict({key: default for key, default, _ in BRIDGE_MODE_OPTIONS}, vehicle_id=1)
        # card id (tracking, teleop_display) -> view values of its node, value label, adjust buttons, apply timer
        self.view_values = {}
        self.view_labels = {}
        self.view_buttons = {}
        self.view_timers = {}
        self.pad_buttons = []
        self.spectator_labels = []
        # display card id -> its camera "적용" button
        self.camera_apply_buttons = {}
        self.selected_card = None
        self.shown_log_version = -1
        self.force_close = False
        # Time-weather tab: GUI values (WEATHER_KEYS), server presets, the clock of the time controls (KST) and
        # whether the sun angles follow it.
        self.weather = dict(tw.INITIAL_WEATHER)
        self.weather_presets = {}
        self.weather_controls = {}
        self.sun_clock = datetime.datetime.now(tw.KST).replace(second=0, microsecond=0)
        self.sun_from_clock = True
        self.sun_latlon = None
        self.time_flow_last = None

        self.setWindowTitle('CARLA Spawn Pose — kiapi_carla_bridge {}'.format(package_version()))
        self.resize(1600, 950)
        self.canvas = MapCanvas(self)

        central = QWidget()
        cl = QVBoxLayout(central)
        cl.setContentsMargins(10, 10, 10, 10)
        cl.addLayout(self._build_top_bar())
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_connection_panel(), 'Connection')
        self.tabs.addTab(self._build_side_panel(), '스폰 포즈')
        self.tabs.addTab(self._build_run_panel(), '실행')
        self.tabs.addTab(self._build_weather_panel(), '시간·날씨')
        self.tabs.addTab(self._build_traffic_panel(), '트래픽')
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self.canvas)
        splitter.addWidget(self.tabs)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([1120, 480])
        cl.addWidget(splitter, 1)
        self.setCentralWidget(central)

        self._update_buttons()
        self._update_traffic_buttons()
        self._set_connection('offline', '오프라인')
        self._load_view_defaults()
        self._load_mode_defaults()
        self._load_guest_mode_defaults()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._poll_events)
        self.timer.start(100)
        self.run_timer = QTimer(self)
        self.run_timer.timeout.connect(self._refresh_run)
        self.run_timer.start(400)
        self.weather_timer = QTimer(self)
        self.weather_timer.setSingleShot(True)
        self.weather_timer.setInterval(WEATHER_APPLY_DELAY_MS)
        self.weather_timer.timeout.connect(self._apply_weather)
        self.time_flow_timer = QTimer(self)
        self.time_flow_timer.timeout.connect(self._advance_time)
        self._update_sun_latlon()
        self._set_sun_clock(self.sun_clock)
        self._update_weather_buttons()
        self._select_card('bridge')
        QTimer.singleShot(0, self.fit_view)

    # ------------------------------------------------------------------ widgets

    def _build_top_bar(self):
        top = QHBoxLayout()
        title = QLabel('CARLA Spawn Pose')
        title.setObjectName('title')
        top.addWidget(title)
        top.addSpacing(16)
        self.conn_label = QLabel()
        top.addWidget(self.conn_label)
        top.addStretch(1)
        btn_fit = QPushButton('전체 보기')
        btn_fit.clicked.connect(self.fit_view)
        top.addWidget(btn_fit)
        self.btn_center = QPushButton('EGO로 이동')
        self.btn_center.clicked.connect(self.center_on_ego)
        top.addWidget(self.btn_center)
        return top

    def _build_connection_panel(self):
        """Bridge role, Mode server/client, CARLA running (first tab; scenario Case A/B/C)."""
        panel = QWidget()
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(10, 8, 4, 0)
        pl.setSpacing(10)

        box = QGroupBox('Connection')
        form = QFormLayout(box)
        form.setSpacing(6)

        self.bridge_role_combo = DarkComboBox()
        self.bridge_role_combo.addItem('CARLA client control', 'carla_client')
        self.bridge_role_combo.addItem('Remote Connection', 'remote_connection')
        self.bridge_role_combo.setCurrentIndex(0)
        form.addRow('Bridge role', self.bridge_role_combo)

        self.connection_hint = QLabel()
        self.connection_hint.setWordWrap(True)
        self.connection_hint.setObjectName('key')
        form.addRow('', self.connection_hint)

        self.mux_mode_combo = DarkComboBox()
        self.mux_mode_combo.addItem('server', 'server')
        self.mux_mode_combo.addItem('client', 'client')
        self.mux_mode_combo.setCurrentIndex(0)
        form.addRow('Mode', self.mux_mode_combo)

        self.server_host_row = QWidget()
        server_row = QHBoxLayout(self.server_host_row)
        server_row.setContentsMargins(0, 0, 0, 0)
        self.server_host_edit = QLineEdit()
        self.server_host_edit.setPlaceholderText('예: 121.185.x.x 또는 192.168.0.10')
        self.server_host_edit.setValidator(QRegExpValidator(
            QRegExp(
                r'^$|^localhost$|^((25[0-5]|2[0-4]\d|[01]?\d\d?)\.){3}'
                r'(25[0-5]|2[0-4]\d|[01]?\d\d?)$'),
            self.server_host_edit))
        server_row.addWidget(self.server_host_edit)
        self.btn_server_connect = QPushButton('Connect')
        self.btn_server_connect.setObjectName('primary')
        self.btn_server_connect.setToolTip(
            'Mode client: dial 대상 mux(8555) / RTSP(8554) 도달 확인')
        self.btn_server_connect.clicked.connect(self._connect_server_host)
        server_row.addWidget(self.btn_server_connect)
        server_row.addStretch(1)
        # Mode client + CARLA N → CARLA client IP; client + CARLA Y → Server host IP (Case B).
        form.addRow('CARLA client IP', self.server_host_row)

        self.carla_running_combo = DarkComboBox()
        self.carla_running_combo.addItem('Y', 'Y')
        self.carla_running_combo.addItem('N', 'N')
        self.carla_running_combo.setCurrentIndex(0)
        form.addRow('CARLA running', self.carla_running_combo)

        self.host_edit = QLineEdit(self.args.host)
        self.host_edit.setPlaceholderText('예: 192.168.0.10 또는 127.0.0.1')
        form.addRow('CARLA host', self.host_edit)
        self.carla_port_row = QWidget()
        port_row = QHBoxLayout(self.carla_port_row)
        port_row.setContentsMargins(0, 0, 0, 0)
        self.port_edit = QLineEdit(str(self.args.port))
        self.port_edit.setFixedWidth(80)
        port_row.addWidget(self.port_edit)
        self.btn_carla_connect = QPushButton('Connect')
        self.btn_carla_connect.setObjectName('primary')
        self.btn_carla_connect.clicked.connect(self.connect)
        port_row.addWidget(self.btn_carla_connect)
        port_row.addStretch(1)
        form.addRow('CARLA port', self.carla_port_row)

        self.bridge_role_combo.currentIndexChanged.connect(self._on_connection_ui_changed)
        self.mux_mode_combo.currentIndexChanged.connect(self._on_connection_ui_changed)
        self.carla_running_combo.currentIndexChanged.connect(self._on_connection_ui_changed)
        pl.addWidget(box)
        pl.addStretch(1)
        self._on_connection_ui_changed()
        return panel

    @staticmethod
    def _combo_data(combo, default=''):
        """UserData of the current combo item, with text fallback if data is missing."""
        data = combo.currentData()
        if data is not None and data != '':
            return str(data)
        text = combo.currentText().strip()
        by_text = {
            'CARLA client control': 'carla_client',
            'Remote Connection': 'remote_connection',
            'server': 'server',
            'client': 'client',
            'Y': 'Y',
            'N': 'N',
        }
        return by_text.get(text, default)

    def _bridge_role(self):
        """'carla_client' or 'remote_connection'."""
        return self._combo_data(self.bridge_role_combo, 'carla_client')

    def _bridge_role_remote(self):
        """True when Bridge role is Remote Connection (85xx)."""
        return self._bridge_role() == 'remote_connection'

    def _bridge_role_connection(self):
        """Alias for Remote Connection (kept for older call sites)."""
        return self._bridge_role_remote()

    def _mux_mode(self):
        """'server' (listen) or 'client' (dial) — this PC."""
        return self._combo_data(self.mux_mode_combo, 'server')

    def _mux_is_client(self):
        """True when Remote Connection + Mode client (this PC dials)."""
        return self._bridge_role_remote() and self._mux_mode() == 'client'

    def _mux_is_server(self):
        """True when Remote Connection + Mode server (this PC listens)."""
        return self._bridge_role_remote() and self._mux_mode() == 'server'

    def _carla_running(self):
        """True when this PC runs/controls the CARLA bridge (Y), or role is client control."""
        if not self._bridge_role_remote():
            return True
        return self._combo_data(self.carla_running_combo, 'Y') == 'Y'

    @staticmethod
    def _normalize_host(host):
        """Strip; map localhost to 127.0.0.1 for GStreamer/MediaMTX."""
        value = (host or '').strip()
        if value.lower() == 'localhost':
            return '127.0.0.1'
        return value

    @staticmethod
    def _is_loopback_host(host):
        h = SpawnPoseWindow._normalize_host(host).lower()
        return h in ('127.0.0.1', '::1') or h.startswith('127.')

    def _server_host(self):
        """Peer IP when Mode=client; empty defaults to 127.0.0.1 for same-PC tests."""
        value = self._normalize_host(self.server_host_edit.text())
        if not value and self._mux_is_client():
            return '127.0.0.1'
        return value

    def _dial_host_label(self):
        """Mode client dial target: CARLA client (Case C) or remote Server host (Case B)."""
        if self._mux_is_client() and not self._carla_running():
            return 'CARLA client IP'
        return 'Server host IP'

    def _set_form_row_visible(self, field, visible):
        field.setVisible(visible)
        form = field.parentWidget().layout() if field.parentWidget() is not None else None
        if isinstance(form, QFormLayout):
            label_w = form.labelForField(field)
            if label_w is not None:
                label_w.setVisible(visible)

    def _set_form_row_label(self, field, text):
        form = field.parentWidget().layout() if field.parentWidget() is not None else None
        if isinstance(form, QFormLayout):
            label_w = form.labelForField(field)
            if label_w is not None:
                label_w.setText(text)

    def _on_connection_ui_changed(self, *_args):
        remote = self._bridge_role_remote()
        client = self._mux_is_client()
        carla_y = self._carla_running()
        dial_label = self._dial_host_label()
        if remote:
            self.connection_hint.setText(
                'Remote Connection (85xx). Mode server=open ports; '
                'client=dial {}.\n'
                'Case C (LAN): other PC=client+CARLA N → CARLA client IP.\n'
                'Case B (NAT): CARLA PC=client+CARLA Y → Server host=public IP.'.format(
                    dial_label))
        else:
            self.connection_hint.setText(
                'Case A: this PC dials CARLA server (2000/2001) and runs the bridge (DDS).')
        for field in (self.mux_mode_combo, self.server_host_row, self.carla_running_combo):
            self._set_form_row_visible(field, remote)
        self._set_form_row_label(self.server_host_row, dial_label)
        self.server_host_edit.setEnabled(remote and client)
        self.btn_server_connect.setEnabled(remote and client)
        self.btn_server_connect.setToolTip(
            'Mode client: {} mux(8555) / RTSP(8554) 도달 확인'.format(dial_label))
        for field in (self.host_edit, self.carla_port_row):
            self._set_form_row_visible(field, carla_y)
        self.host_edit.setEnabled(carla_y)
        self.port_edit.setEnabled(carla_y)
        self.btn_carla_connect.setEnabled(carla_y)
        # port row label follows host_edit
        if remote:
            box = self.run_options.get('param') if hasattr(self, 'run_options') else None
            if box is not None and box.findText('wired_rtsp_broadcast') >= 0:
                self._prefer_combo(box, 'wired_rtsp_broadcast')

    def _build_side_panel(self):
        panel = QWidget()
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(10, 0, 4, 0)
        pl.setSpacing(8)
        repaint = self.canvas.update

        layers = QGroupBox('지도 레이어')
        grid = QGridLayout(layers)
        grid.setSpacing(6)
        self.map_combo = DarkComboBox()
        self.map_combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.map_combo.setMinimumContentsLength(16)
        self.map_combo.setMaxVisibleItems(20)
        self.map_combo.view().setMinimumWidth(520)
        for i, (label, path) in enumerate(self.maps):
            self.map_combo.addItem(label)
            self.map_combo.setItemData(i, path, Qt.ToolTipRole)
        self.map_combo.setCurrentIndex(self.map_index)
        self.map_combo.setToolTip(self.maps[self.map_index][1])
        self.map_combo.activated.connect(self._change_map)
        key = QLabel('HD 맵')
        key.setObjectName('key')
        grid.addWidget(key, 0, 0)
        grid.addWidget(self.map_combo, 0, 1, 1, 2)
        self.toggles['all_maps'] = make_toggle('화면 안 모든 HD 맵', True, self._all_maps_toggled)
        self.toggles['all_maps'].setToolTip('선택한 맵 외에 화면에 걸친 맵도 백그라운드로 불러와 그립니다')
        grid.addWidget(self.toggles['all_maps'], 1, 0)
        self.maps_label = QLabel()
        self.maps_label.setObjectName('hint')
        self.maps_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        grid.addWidget(self.maps_label, 1, 1, 1, 2)
        entries = [(name, label, visible) for name, label, _, _, _, _, visible in LAYERS]
        entries += [('spawn', '스폰 포인트', True), ('spawn_numbers', '스폰 번호', True), ('grid', '격자', True)]
        for i, (name, label, visible) in enumerate(entries):
            self.toggles[name] = make_toggle(label, visible, repaint)
            grid.addWidget(self.toggles[name], 2 + i // 3, i % 3)
        self._update_layer_toggles()
        pl.addWidget(layers)

        click = QGroupBox('지도 클릭')
        cl = QGridLayout(click)
        cl.setSpacing(6)
        self.mode_group = QButtonGroup(self)
        self.mode_group.setExclusive(True)
        self.toggles['pick'] = make_toggle('스폰 포인트 선택', True, repaint)
        self.toggles['manual'] = make_toggle('수동 포즈', False, repaint)
        for i, name in enumerate(('pick', 'manual')):
            self.mode_group.addButton(self.toggles[name])
            cl.addWidget(self.toggles[name], 0, i)
        self.toggles['snap'] = make_toggle('차로 스냅 (A2_LINK)', False)
        self.toggles['follow'] = make_toggle('EGO 따라가기', False, self._follow_ego)
        cl.addWidget(self.toggles['snap'], 1, 0)
        cl.addWidget(self.toggles['follow'], 1, 1)
        hint = QLabel('수동 포즈: 누른 곳이 위치, 드래그 방향이 heading · 오른쪽 드래그: 이동 · 휠: 확대')
        hint.setObjectName('hint')
        hint.setWordWrap(True)
        cl.addWidget(hint, 2, 0, 1, 2)
        pl.addWidget(click)

        pose = QGroupBox('포즈 (CARLA 좌표, m / deg)')
        pv = QVBoxLayout(pose)
        fields = QGridLayout()
        fields.setHorizontalSpacing(8)
        validator = QDoubleValidator()
        validator.setLocale(QLocale.c())
        validator.setNotation(QDoubleValidator.StandardNotation)
        self.field_edits = {}
        for i, key in enumerate(('x', 'y', 'z', 'yaw')):
            edit = QLineEdit()
            edit.setValidator(validator)
            edit.returnPressed.connect(self._pose_from_fields)
            self.field_edits[key] = edit
            label = QLabel(key)
            label.setObjectName('key')
            fields.addWidget(label, i // 2, (i % 2) * 2)
            fields.addWidget(edit, i // 2, (i % 2) * 2 + 1)
        btn_fields = QPushButton('입력값 적용')
        btn_fields.clicked.connect(self._pose_from_fields)
        fields.addWidget(btn_fields, 2, 0, 1, 4)
        pv.addLayout(fields)
        self.source_label = QLabel('포즈 없음')
        self.source_label.setObjectName('hint')
        self.source_label.setWordWrap(True)
        pv.addWidget(self.source_label)
        self.yaml_edit = self._code_row(pv)
        self.index_edit = self._code_row(pv)
        pl.addWidget(pose)

        ego = QGroupBox('EGO 차량')
        ev = QVBoxLayout(ego)
        form = QFormLayout()
        form.setHorizontalSpacing(12)
        self.role_edit = QLineEdit(self.args.role_name)
        self.role_edit.textChanged.connect(self._on_role_changed)
        # Editable so a wildcard filter (e.g. vehicle.kiapi.*) can still be typed.
        self.blueprint_combo = DarkComboBox()
        self.blueprint_combo.setEditable(True)
        self.blueprint_combo.setInsertPolicy(QComboBox.NoInsert)
        self.blueprint_combo.setMaxVisibleItems(20)
        self.blueprint_combo.addItem(self.args.filter)
        for text, edit in (('role_name', self.role_edit), ('blueprint', self.blueprint_combo)):
            label = QLabel(text)
            label.setObjectName('key')
            form.addRow(label, edit)
        ev.addLayout(form)
        self.ego_label = QLabel('연결되지 않음')
        self.ego_label.setWordWrap(True)
        self.ego_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        ev.addWidget(self.ego_label)
        buttons = QHBoxLayout()
        self.btn_teleport = QPushButton('순간이동')
        self.btn_teleport.setObjectName('primary')
        self.btn_teleport.clicked.connect(self._teleport)
        self.btn_spawn = QPushButton('스폰')
        self.btn_spawn.clicked.connect(self._spawn)
        buttons.addWidget(self.btn_teleport)
        buttons.addWidget(self.btn_spawn)
        ev.addLayout(buttons)

        lights_title = QLabel('차량 라이트')
        lights_title.setObjectName('key')
        ev.addWidget(lights_title)
        self.lights_status = QLabel('연결 후 ego 차량의 VehicleLightState를 시험합니다')
        self.lights_status.setObjectName('hint')
        self.lights_status.setWordWrap(True)
        self.lights_status.setToolTip('블루프린트에 Light 컴포넌트가 있어야 화면에 보입니다. '
                                      '동기 모드에서는 tick 클라이언트가 있어야 반영됩니다')
        ev.addWidget(self.lights_status)
        self.light_checks = {}
        lights_grid = QGridLayout()
        lights_grid.setHorizontalSpacing(6)
        lights_grid.setVerticalSpacing(4)
        for i, (name, _bit) in enumerate(VEHICLE_LIGHT_FLAGS):
            check = make_toggle(name, False)
            check.setToolTip('VehicleLightState.{}'.format(name))
            self.light_checks[name] = check
            lights_grid.addWidget(check, i // 3, i % 3)
        ev.addLayout(lights_grid)
        light_buttons = QHBoxLayout()
        self.btn_lights_all = QPushButton('전부 켜기')
        self.btn_lights_all.setToolTip('알려진 라이트 비트를 모두 켭니다 ({})'.format(VEHICLE_LIGHT_ALL))
        self.btn_lights_all.clicked.connect(lambda: self._set_vehicle_lights(VEHICLE_LIGHT_ALL))
        self.btn_lights_none = QPushButton('끄기')
        self.btn_lights_none.clicked.connect(lambda: self._set_vehicle_lights(0))
        self.btn_lights_apply = QPushButton('적용')
        self.btn_lights_apply.setObjectName('primary')
        self.btn_lights_apply.setToolTip('체크한 플래그를 set_light_state로 보냅니다')
        self.btn_lights_apply.clicked.connect(self._apply_vehicle_lights)
        self.btn_lights_read = QPushButton('서버 값 읽기')
        self.btn_lights_read.clicked.connect(lambda: self.worker.request('lights_get'))
        for btn in (self.btn_lights_all, self.btn_lights_none, self.btn_lights_apply, self.btn_lights_read):
            light_buttons.addWidget(btn)
        ev.addLayout(light_buttons)
        pl.addWidget(ego)

        log_box = QGroupBox('로그')
        lv = QVBoxLayout(log_box)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(500)
        self.log_view.setMinimumHeight(100)
        lv.addWidget(self.log_view)
        pl.addWidget(log_box, 1)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        scroll.setMinimumWidth(440)
        return scroll

    def _build_run_panel(self):
        panel = QWidget()
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(10, 8, 4, 0)
        pl.setSpacing(8)
        head = QHBoxLayout()
        for state in (pr.OFF, pr.STARTING, pr.RUNNING, pr.STOPPING, pr.FAILED):
            label = QLabel('● ' + STATE_TEXT[state])
            label.setStyleSheet('color: {}; padding: 0 4px; font-size: 11px;'.format(STATE_COLORS[state]))
            head.addWidget(label)
        head.addStretch(1)
        btn_stop_all = QPushButton('전체 종료')
        btn_stop_all.clicked.connect(self._stop_all_commands)
        head.addWidget(btn_stop_all)
        pl.addLayout(head)

        cards = QWidget()
        cv = QVBoxLayout(cards)
        cv.setContentsMargins(0, 0, 4, 0)
        cv.setSpacing(8)
        for cid, title, description, _ in COMMANDS:
            card = CommandCard(cid, title, description)
            card.toggled.connect(self._toggle_command)
            card.selected.connect(self._select_card)
            self.cards[cid] = card
            cv.addWidget(card)
        cv.addStretch(1)

        def combo(card, key, items, label, row=0):
            box = DarkComboBox()
            box.addItems(items)
            self.run_options[key] = card.add_option(box, label, row)

        def toggle(card, key, text, checked=False, row=0):
            self.run_options[key] = card.add_option(make_toggle(text, checked), row=row)

        bridge = self.cards['bridge']
        # 1) Main logic: publish / subscribe / none
        mode_items = {'operation': BRIDGE_OPERATIONS, 'transform': TRANSFORM_MODES, 'publish': PUBLISH_MODES,
                      'subscribe': SUBSCRIBE_SOURCES}
        mode_labels = {'transform': 'mode', 'publish': 'TF', 'subscribe': 'source', 'operation': 'operation'}
        combo(bridge, 'transform', TRANSFORM_MODES, 'mode', row=0)
        self.run_options['transform'].setToolTip(BRIDGE_MODE_OPTIONS[0][2])
        self.run_options['transform'].currentTextChanged.connect(self._refresh_run)

        # 2) publish: vehicle + TF mode
        combo(bridge, 'vehicle', self.bridge_vehicles or ['ioniq5'], 'vehicle', row=1)
        combo(bridge, 'param', [], 'param', row=1)
        self.run_options['vehicle'].setToolTip('2) publish / subscribe 센서 ego: config/010/<vehicle>/')
        self.run_options['param'].setToolTip('config/010/<vehicle>/<param>.yaml (params_file)')
        self._prefer_combo(self.run_options['vehicle'], 'ioniq5')
        self._fill_bridge_params(prefer='default')
        combo(bridge, 'publish', PUBLISH_MODES, 'TF', row=1)
        self.run_options['publish'].setToolTip(BRIDGE_MODE_OPTIONS[1][2])
        self.run_options['publish'].currentTextChanged.connect(self._refresh_run)
        combo(bridge, 'truth_source', EVALUATE_TRUTH_SOURCES, 'truth', row=1)
        self.run_options['truth_source'].setToolTip(
            'evaluate: map 좌표계와 truth pose를 계산하는 방식 (direct, gnss, osm_based_gnss, truth_utm, osm_based_truth)')
        self.run_options['truth_source'].currentTextChanged.connect(self._refresh_run)

        # 3) subscribe: source (autoware / teleop) + teleop vehicle ID
        combo(bridge, 'subscribe', SUBSCRIBE_SOURCES, 'source', row=2)
        self.run_options['subscribe'].setToolTip(BRIDGE_MODE_OPTIONS[2][2])
        self.run_options['subscribe'].currentTextChanged.connect(self._refresh_run)
        vehicle_id = QSpinBox()
        vehicle_id.setRange(0, 255)
        vehicle_id.setValue(self.mode_defaults['vehicle_id'])
        vehicle_id.setToolTip('source teleop: 따라갈 teleop 차량 ID (센서 ego용). 표시만이면 teleop 표시 카드')
        vehicle_id.valueChanged.connect(self._refresh_run)
        self.run_options['vehicle_id'] = bridge.add_option(vehicle_id, 'ID', row=2)
        subscribe_hint = QLabel('표시만 → teleop 표시 / Autoware 표시 카드 (브리지 불필요). '
                                '여기 subscribe는 ego+센서용')
        subscribe_hint.setObjectName('hint')
        subscribe_hint.setWordWrap(True)
        subscribe_hint.setStyleSheet('color: #eab308;')
        self.run_options['subscribe_hint'] = bridge.add_option(subscribe_hint, row=2, live=True)

        # Secondary: operation + spawn point (both modes)
        combo(bridge, 'operation', BRIDGE_OPERATIONS, 'operation', row=3)
        self.run_options['operation'].setToolTip(BRIDGE_MODE_OPTIONS[3][2])
        self.run_options['operation'].currentTextChanged.connect(self._refresh_run)
        toggle(bridge, 'from_spawn', '스폰 포인트에서 시작', row=3)
        self.run_options['from_spawn'].stateChanged.connect(lambda _state: self._refresh_run())
        guest = self.cards['guest']
        combo(guest, 'guest_transform', TRANSFORM_MODES, 'mode', row=0)
        self.run_options['guest_transform'].setToolTip(
            '게스트 차량의 mode.transform: publish CARLA→odometry/TF · subscribe 외부 pose→게스트 차량+센서 · '
            'none odometry만')
        self.run_options['guest_transform'].currentTextChanged.connect(self._refresh_run)
        combo(guest, 'guest_vehicle', self.bridge_vehicles or ['mkz'], 'vehicle', row=1)
        combo(guest, 'guest_param', [], 'config', row=1)
        self.run_options['guest_vehicle'].setToolTip('게스트 차량 config 폴더: config/010/<vehicle>/')
        self.run_options['guest_param'].setToolTip('config/010/<vehicle>/<config>.yaml (params_file)')
        self._prefer_combo(self.run_options['guest_vehicle'], 'mkz')
        self._fill_guest_params(prefer='wifi_guest')
        combo(guest, 'guest_publish', PUBLISH_MODES, 'TF', row=1)
        self.run_options['guest_publish'].setToolTip('publish: ego pose TF 방식 (docs/localization_modes.md)')
        self.run_options['guest_publish'].currentTextChanged.connect(self._refresh_run)
        combo(guest, 'guest_truth_source', EVALUATE_TRUTH_SOURCES, 'truth', row=1)
        self.run_options['guest_truth_source'].setToolTip(
            'evaluate: map 좌표계와 truth pose를 계산하는 방식')
        self.run_options['guest_truth_source'].currentTextChanged.connect(self._refresh_run)
        combo(guest, 'guest_subscribe', SUBSCRIBE_SOURCES, 'source', row=2)
        self.run_options['guest_subscribe'].setToolTip(
            'subscribe 소스: autoware (/localization/kinematic_state), teleop (/server/display_out)')
        self.run_options['guest_subscribe'].currentTextChanged.connect(self._refresh_run)
        guest_vehicle_id = QSpinBox()
        guest_vehicle_id.setRange(0, 255)
        guest_vehicle_id.setValue(1)
        guest_vehicle_id.setToolTip('source teleop: 따라갈 teleop 차량 ID')
        guest_vehicle_id.valueChanged.connect(self._refresh_run)
        self.run_options['guest_vehicle_id'] = guest.add_option(guest_vehicle_id, 'ID', row=2)
        guest_role = QLineEdit('guest_vehicle')
        guest_role.setMinimumWidth(130)
        guest_role.setToolTip(
            'CARLA 서버에서 게스트 차량의 role_name. 호스트 차량과 다른 이름을 입력하세요. '
            'ROS 토픽과 TF 프레임은 /carla/ego_vehicle 이름을 사용합니다.')
        guest_role.textChanged.connect(self._refresh_run)
        self.run_options['guest_role_name'] = guest.add_option(guest_role, 'CARLA role_name', row=3)
        self.run_options['guest_vehicle'].currentTextChanged.connect(self._on_guest_vehicle_changed)
        self.run_options['guest_param'].currentTextChanged.connect(lambda _text: self._load_guest_mode_defaults())

        stream = self.cards['rtsp_stream']
        combo(stream, 'stream_vehicle', self.bridge_vehicles or ['ioniq5'], 'vehicle', row=0)
        combo(stream, 'stream_param', list_stream_params(self.bridge_vehicles[0] if self.bridge_vehicles else 'ioniq5')
              or ['wireless_rtsp_stream'], 'param', row=0)
        self.run_options['stream_vehicle'].setToolTip('config/010/<vehicle>/ (원격 stream)')
        self.run_options['stream_param'].setToolTip(
            'config/010/<vehicle>/<param>.yaml (기본 wireless_rtsp_stream)')
        self._prefer_combo(self.run_options['stream_vehicle'], 'ioniq5')
        self._prefer_combo(self.run_options['stream_param'], 'wireless_rtsp_stream')
        self.run_options['stream_vehicle'].currentTextChanged.connect(self._on_stream_vehicle_changed)
        self._build_tracking_options(self.cards['tracking'])
        toggle(self.cards['net_check'], 'stream', '스트림 테스트')
        toggle(self.cards['vehicle_info'], 'no_drive', '정적 값만 (주행 측정 없음)', True)
        self._build_teleop_options(self.cards['teleop_display'])
        self._build_autoware_options(self.cards['autoware_display'])
        for card in self.cards.values():
            card.finish_options()
        # View/mode defaults follow the chosen config/010/<vehicle>/<param>.yaml.
        self.run_options['vehicle'].currentTextChanged.connect(self._on_bridge_vehicle_changed)
        self.run_options['param'].currentTextChanged.connect(lambda _text: self._load_view_defaults())
        self.run_options['param'].currentTextChanged.connect(lambda _text: self._load_mode_defaults())

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(cards)

        log_box = QGroupBox('명령 로그')
        lv = QVBoxLayout(log_box)
        log_head = QHBoxLayout()
        self.run_log_title = QLabel()
        self.run_log_title.setObjectName('key')
        log_head.addWidget(self.run_log_title, 1)
        btn_clear = QPushButton('로그 지우기')
        btn_clear.clicked.connect(self._clear_command_log)
        log_head.addWidget(btn_clear)
        lv.addLayout(log_head)
        self.run_log = QPlainTextEdit()
        self.run_log.setReadOnly(True)
        self.run_log.setMaximumBlockCount(pr.LOG_MAX_LINES)
        self.run_log.setLineWrapMode(QPlainTextEdit.NoWrap)
        lv.addWidget(self.run_log)

        split = QSplitter(Qt.Vertical)
        split.addWidget(scroll)
        split.addWidget(log_box)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([560, 320])
        pl.addWidget(split, 1)
        return panel

    def _build_tracking_options(self, card):
        """View and its values (row 0), view adjust (row 1), free camera buttons (rows 2-3) and the spectator
        pose (row 4)."""
        view = DarkComboBox()
        view.addItems(TRACKING_VIEWS)
        view.setToolTip('free: 노드가 서버 화면(spectator)을 놓고, 아래 버튼으로 직접 움직입니다')
        self.run_options['view'] = card.add_option(view, 'view', live=True)
        view.currentTextChanged.connect(self._on_tracking_view_changed)
        self._add_view_adjust(card, 'tracking', 1, 0)
        self._add_camera_pad(card, 'tracking', 2)
        self._add_spectator_label(card, 4)

    def _build_teleop_options(self, card):
        """Config path, display toggles, object models, camera (track vehicle / focus infra), view adjust,
        manual camera and spectator pose."""
        config = QLineEdit(TELEOP_CONFIG)
        config.setMinimumWidth(220)
        config.textChanged.connect(self._refresh_run)
        config.textChanged.connect(lambda _text: self._load_teleop_display_ui())
        self.run_options['teleop_config'] = card.add_option(config, 'config')

        display_panel = QWidget()
        display_layout = QVBoxLayout(display_panel)
        display_layout.setContentsMargins(0, 0, 0, 0)
        display_layout.setSpacing(4)
        display_head = QHBoxLayout()
        display_head.addWidget(QLabel('display'))
        btn_all = QPushButton('전체 켜기')
        btn_all.setToolTip('표시 항목을 모두 켭니다 (YAML display 섹션에 저장)')
        btn_all.clicked.connect(self._teleop_display_all_on)
        display_head.addWidget(btn_all)
        display_head.addStretch(1)
        display_layout.addLayout(display_head)
        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)
        self.teleop_display_toggles = {}
        for i, key in enumerate(TELEOP_DISPLAY_KEYS):
            box = make_toggle(key, DEFAULT_DISPLAY[key])
            box.toggled.connect(lambda _checked, k=key: self._on_teleop_display_toggle(k))
            self.teleop_display_toggles[key] = box
            grid.addWidget(box, i // 4, i % 4)
        display_layout.addLayout(grid)
        card.add_option(display_panel, row=1, live=True)

        models_panel = QWidget()
        models_layout = QVBoxLayout(models_panel)
        models_layout.setContentsMargins(0, 0, 0, 0)
        models_layout.setSpacing(4)
        models_layout.addWidget(QLabel('object_models (type → blueprint)'))
        self.teleop_object_combos = {}
        form = QGridLayout()
        form.setHorizontalSpacing(6)
        form.setVerticalSpacing(4)
        row = 0
        for label in OBJECT_LABELS:
            if label == 'car':
                continue
            form.addWidget(QLabel(label), row, 0)
            combo = DarkComboBox()
            combo.setMinimumWidth(180)
            combo.currentTextChanged.connect(lambda _text, name=label: self._on_teleop_object_model_changed(name))
            self.teleop_object_combos[label] = combo
            form.addWidget(combo, row, 1)
            row += 1
        models_layout.addLayout(form)
        models_layout.addWidget(QLabel('car (크기 매칭 후보, 다중 선택)'))
        self.teleop_car_list = QListWidget()
        self.teleop_car_list.setSelectionMode(QListWidget.MultiSelection)
        self.teleop_car_list.setMaximumHeight(110)
        self.teleop_car_list.itemSelectionChanged.connect(lambda: self._on_teleop_object_model_changed('car'))
        models_layout.addWidget(self.teleop_car_list)
        card.add_option(models_panel, row=2, live=True)

        mode = DarkComboBox()
        mode.addItems(TELEOP_CAMERA_MODES)
        self.run_options['camera_mode'] = card.add_option(mode, 'camera', 3, live=True)
        target = QSpinBox()
        target.setRange(0, 255)
        self.run_options['camera_target_id'] = card.add_option(target, 'ID', 3, live=True)
        view = DarkComboBox()
        view.addItems(['chase', 'top'])
        self.run_options['camera_view'] = card.add_option(view, 'view', 3, live=True)
        for widget in (mode, view):
            widget.currentTextChanged.connect(self._refresh_run)
        view.currentTextChanged.connect(lambda _text: self._update_view_label('teleop_display'))
        target.valueChanged.connect(self._refresh_run)
        self._add_camera_apply(card, 'teleop_display', 3)
        btn_track = QPushButton('차량 추적')
        btn_track.setToolTip('camera_mode=vehicle 로 적용 (실행 중인 teleop 표시 노드)')
        btn_track.clicked.connect(lambda: self._teleop_camera_preset('vehicle'))
        card.add_option(btn_track, row=3, live=True)
        btn_infra = QPushButton('인프라 초점')
        btn_infra.setToolTip('camera_mode=infra 로 적용 (실행 중인 teleop 표시 노드)')
        btn_infra.clicked.connect(lambda: self._teleop_camera_preset('infra'))
        card.add_option(btn_infra, row=3, live=True)
        self._add_view_adjust(card, 'teleop_display', 4, 5)
        self._add_camera_pad(card, 'teleop_display', 6)
        self._add_spectator_label(card, 8)
        self._teleop_ui_loading = False
        self._fill_teleop_object_blueprint_widgets()
        self._load_teleop_display_ui()

    def _build_autoware_options(self, card):
        """Display config and map frame (row 0, items on/off are in the file), camera (row 1), view adjust and
        its values (rows 2-3), free camera buttons (rows 4-5) and the spectator pose (row 6)."""
        config = QLineEdit(AUTOWARE_CONFIG)
        config.setMinimumWidth(220)
        config.textChanged.connect(self._refresh_run)
        self.run_options['aw_config'] = card.add_option(config, 'config')
        frame = DarkComboBox()
        frame.addItems(SUBSCRIBE_MAP_FRAMES)
        frame.setToolTip('Autoware map 좌표: osm (map_projector_info), utm (UTM52N), '
                         'carla (CARLA 월드). 기본값은 vehicle config의 mode.subscribe.autoware.map_frame')
        frame.currentTextChanged.connect(self._refresh_run)
        self.run_options['aw_map_frame'] = card.add_option(frame, 'map')

        mode = DarkComboBox()
        mode.addItems(AUTOWARE_CAMERA_MODES)
        mode.setToolTip('ego: 서버 화면(spectator)이 Autoware ego를 따라감 · none: 건드리지 않음')
        self.run_options['aw_camera_mode'] = card.add_option(mode, 'camera', 1, live=True)
        view = DarkComboBox()
        view.addItems(['chase', 'top'])
        self.run_options['aw_camera_view'] = card.add_option(view, 'view', 1, live=True)
        for widget in (mode, view):
            widget.currentTextChanged.connect(self._refresh_run)
        view.currentTextChanged.connect(lambda _text: self._update_view_label('autoware_display'))
        self._add_camera_apply(card, 'autoware_display', 1)
        self._add_view_adjust(card, 'autoware_display', 2, 3)
        self._add_camera_pad(card, 'autoware_display', 4)
        self._add_spectator_label(card, 6)

    def _add_camera_apply(self, card, cid, row):
        button = card.add_option(QPushButton('적용'), row=row, live=True)
        button.setToolTip('실행 중인 노드에 카메라 설정 적용 (ros2 param load)')
        button.clicked.connect(lambda _checked=False, c=cid: self._apply_camera(c))
        self.camera_apply_buttons[cid] = button

    @staticmethod
    def _arrow_button(text, tooltip, repeat=True):
        button = QPushButton(text)
        button.setObjectName('arrow')
        button.setToolTip(tooltip)
        if repeat:
            button.setAutoRepeat(True)
            button.setAutoRepeatDelay(300)
            button.setAutoRepeatInterval(100)
        return button

    def _add_view_adjust(self, card, cid, row, label_row):
        """Buttons that change the view of the node the card starts (camera following a vehicle) and the label
        with its values."""
        self.view_values[cid] = dict(VIEW_DEFAULTS)
        self.view_buttons[cid] = []
        for i, (text, tooltip, action, sign) in enumerate(VIEW_BUTTONS):
            button = self._arrow_button(text, tooltip, repeat=action != 'reset')
            button.clicked.connect(lambda _checked=False, c=cid, a=action, s=sign: self._adjust_view(c, a, s))
            card.add_option(button, '시점' if i == 0 else None, row, live=True)
            self.view_buttons[cid].append((button, action))
        label = QLabel()
        label.setObjectName('hint')
        self.view_labels[cid] = card.add_option(label, row=label_row, live=True)
        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.setInterval(VIEW_APPLY_DELAY_MS)
        timer.timeout.connect(lambda c=cid: self._apply_view(c))
        self.view_timers[cid] = timer

    def _add_camera_pad(self, card, cid, row):
        """Free camera buttons moving the spectator directly (rows row and row + 1) with their steps."""
        for text, tooltip, offset, steps in CAMERA_BUTTONS:
            button = self._arrow_button(text, tooltip)
            button.clicked.connect(lambda _checked=False, c=cid, s=steps: self._move_spectator(c, *s))
            self.pad_buttons.append(card.add_option(button, '자유' if text == '↑' else None, row + offset,
                                                    live=True))
        move_step = QDoubleSpinBox()
        move_step.setRange(0.1, 100.0)
        move_step.setValue(2.0)
        move_step.setSuffix(' m')
        move_step.setToolTip('이동 간격 (시점 조정의 높이/거리 간격도 이 값)')
        self.run_options[cid + '_move_step'] = card.add_option(move_step, '간격', row, live=True)
        turn_step = QDoubleSpinBox()
        turn_step.setRange(1.0, 90.0)
        turn_step.setValue(5.0)
        turn_step.setSuffix('°')
        turn_step.setToolTip('회전 간격 (시점 조정의 회전/pitch 간격도 이 값)')
        self.run_options[cid + '_turn_step'] = card.add_option(turn_step, '간격', row + 1, live=True)

    def _add_spectator_label(self, card, row):
        label = QLabel('자유 카메라: 버튼으로 서버 화면(spectator)을 직접 움직입니다')
        label.setObjectName('hint')
        self.spectator_labels.append(card.add_option(label, row=row, live=True))

    def _teleop_config_abs_path(self):
        """Absolute path of the teleop display config (share/config or source tree)."""
        path = os.path.expanduser(self.run_options['teleop_config'].text().strip() or TELEOP_CONFIG)
        if os.path.isabs(path):
            return path
        return package_config_file(path)

    def _read_teleop_yaml(self):
        path = self._teleop_config_abs_path()
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        if not isinstance(data, dict):
            raise ValueError('display config must be a mapping')
        return path, data

    def _write_teleop_yaml(self, data):
        path = self._teleop_config_abs_path()
        with open(path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(data, f, default_flow_style=False, allow_unicode=True, sort_keys=False)
        return path

    def _teleop_blueprint_choices(self):
        vehicles = list(getattr(self, 'traffic_npc_bps', {}).get('vehicle') or [])
        walkers = list(getattr(self, 'traffic_npc_bps', {}).get('walker') or [])
        if not vehicles:
            vehicles = [self.blueprint_combo.itemText(i) for i in range(self.blueprint_combo.count())]
        return vehicles, walkers

    def _fill_teleop_object_blueprint_widgets(self):
        """Fill type combos and the car multi-select from the server blueprint list (or defaults)."""
        vehicles, walkers = self._teleop_blueprint_choices()
        vehicle_items = [TELEOP_NULL_MODEL] + vehicles
        walker_items = [TELEOP_NULL_MODEL] + (walkers or vehicles)
        for name, combo in self.teleop_object_combos.items():
            items = walker_items if name == 'pedestrian' else vehicle_items
            current = combo.currentText()
            combo.blockSignals(True)
            combo.clear()
            combo.addItems(items)
            if current and combo.findText(current) >= 0:
                combo.setCurrentText(current)
            combo.blockSignals(False)
        selected = {item.text() for item in self.teleop_car_list.selectedItems()}
        self.teleop_car_list.blockSignals(True)
        self.teleop_car_list.clear()
        for blueprint in vehicles:
            entry = QListWidgetItem(blueprint)
            self.teleop_car_list.addItem(entry)
            if blueprint in selected:
                entry.setSelected(True)
        self.teleop_car_list.blockSignals(False)

    def _load_teleop_display_ui(self):
        """Load display toggles and object_models from the teleop YAML into the card widgets."""
        if not hasattr(self, 'teleop_display_toggles'):
            return
        self._teleop_ui_loading = True
        try:
            _path, data = self._read_teleop_yaml()
        except (OSError, ValueError, yaml.YAMLError) as e:
            self._teleop_ui_loading = False
            self.log('teleop display config: {}'.format(e), 'warn')
            return
        display = dict(DEFAULT_DISPLAY)
        raw_display = data.get('display') or {}
        if isinstance(raw_display, dict):
            for key, value in raw_display.items():
                if key in display and isinstance(value, bool):
                    display[key] = value
        for key, box in self.teleop_display_toggles.items():
            box.blockSignals(True)
            box.setChecked(display.get(key, DEFAULT_DISPLAY[key]))
            box.blockSignals(False)

        models = dict(DEFAULT_OBJECT_MODELS)
        raw_models = data.get('object_models') or {}
        if isinstance(raw_models, dict):
            for key, value in raw_models.items():
                name = str(key).strip().lower()
                if name in models:
                    models[name] = value
        for name, combo in self.teleop_object_combos.items():
            value = models.get(name)
            text = TELEOP_NULL_MODEL if value is None else str(value)
            combo.blockSignals(True)
            if combo.findText(text) < 0 and text != TELEOP_NULL_MODEL:
                combo.insertItem(1, text)
            combo.setCurrentText(text if combo.findText(text) >= 0 else TELEOP_NULL_MODEL)
            combo.blockSignals(False)
        car = models.get('car')
        if isinstance(car, str):
            car = [car]
        elif not isinstance(car, list):
            car = []
        wanted = {str(item).strip() for item in car if item}
        self.teleop_car_list.blockSignals(True)
        for i in range(self.teleop_car_list.count()):
            item = self.teleop_car_list.item(i)
            item.setSelected(item.text() in wanted)
            if item.text() in wanted:
                wanted.discard(item.text())
        for blueprint in sorted(wanted):
            entry = QListWidgetItem(blueprint)
            entry.setSelected(True)
            self.teleop_car_list.addItem(entry)
        self.teleop_car_list.blockSignals(False)
        self._teleop_ui_loading = False

    def _on_teleop_display_toggle(self, _key):
        if getattr(self, '_teleop_ui_loading', False):
            return
        try:
            path, data = self._read_teleop_yaml()
            display = dict(data.get('display') or {})
            for key, box in self.teleop_display_toggles.items():
                display[key] = box.isChecked()
            data['display'] = display
            self._write_teleop_yaml(data)
            self.log('teleop display 저장: {}'.format(path), 'ok')
        except (OSError, ValueError, yaml.YAMLError) as e:
            self.log('teleop display 저장 실패: {}'.format(e), 'error')

    def _teleop_display_all_on(self):
        self._teleop_ui_loading = True
        for box in self.teleop_display_toggles.values():
            box.blockSignals(True)
            box.setChecked(True)
            box.blockSignals(False)
        self._teleop_ui_loading = False
        self._on_teleop_display_toggle(None)

    def _on_teleop_object_model_changed(self, _name):
        if getattr(self, '_teleop_ui_loading', False):
            return
        try:
            path, data = self._read_teleop_yaml()
            models = {}
            for name, combo in self.teleop_object_combos.items():
                text = combo.currentText().strip()
                models[name] = None if text in ('', TELEOP_NULL_MODEL) else text
            cars = [item.text() for item in self.teleop_car_list.selectedItems()]
            models['car'] = cars or None
            data['object_models'] = models
            self._write_teleop_yaml(data)
            self.log('teleop object_models 저장: {}'.format(path), 'ok')
        except (OSError, ValueError, yaml.YAMLError) as e:
            self.log('teleop object_models 저장 실패: {}'.format(e), 'error')

    def _teleop_camera_preset(self, mode):
        self.run_options['camera_mode'].setCurrentText(mode)
        self._apply_camera('teleop_display')

    def _build_weather_panel(self):
        panel = QWidget()
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(10, 8, 4, 0)
        pl.setSpacing(8)

        head = QHBoxLayout()
        self.toggles['weather_auto'] = make_toggle('바꾸면 바로 적용', True)
        self.toggles['weather_auto'].setToolTip('값을 바꾸면 {} ms 뒤 서버에 적용합니다. 끄면 "적용"을 누를 때만 '
                                                '보냅니다 (시간 흐름은 항상 적용)'.format(WEATHER_APPLY_DELAY_MS))
        head.addWidget(self.toggles['weather_auto'])
        head.addStretch(1)
        self.btn_weather_read = QPushButton('서버 값 읽기')
        self.btn_weather_read.setToolTip('서버의 현재 날씨를 아래 값으로 불러옵니다')
        self.btn_weather_read.clicked.connect(lambda: self.worker.request('weather_get'))
        head.addWidget(self.btn_weather_read)
        self.btn_weather_apply = QPushButton('적용')
        self.btn_weather_apply.setObjectName('primary')
        self.btn_weather_apply.clicked.connect(self._apply_weather)
        head.addWidget(self.btn_weather_apply)
        pl.addLayout(head)
        self.weather_status = QLabel('서버에 연결하면 현재 날씨를 불러옵니다')
        self.weather_status.setObjectName('hint')
        self.weather_status.setWordWrap(True)
        pl.addWidget(self.weather_status)

        preset_box = QGroupBox('프리셋')
        pg = QHBoxLayout(preset_box)
        self.preset_combo = DarkComboBox()
        self.preset_combo.addItems(tw.PRESETS)
        self.preset_combo.setMaxVisibleItems(len(tw.PRESETS))
        pg.addWidget(self.preset_combo, 1)
        self.btn_preset = QPushButton('불러오기')
        self.btn_preset.setToolTip('carla.WeatherParameters 프리셋 값을 아래에 채웁니다. 프리셋의 방위각은 -1이라 '
                                   '현재 값을 유지합니다')
        self.btn_preset.clicked.connect(self._load_preset)
        pg.addWidget(self.btn_preset)
        pl.addWidget(preset_box)

        sun_box = QGroupBox('시각 (태양 위치)')
        grid = QGridLayout(sun_box)
        grid.setHorizontalSpacing(8)
        grid.setColumnStretch(1, 1)

        def key_label(text, row):
            label = QLabel(text)
            label.setObjectName('key')
            grid.addWidget(label, row, 0)

        key_label('날짜', 0)
        date_row = QHBoxLayout()
        self.date_edit = QDateEdit()
        self.date_edit.setDisplayFormat('yyyy-MM-dd')
        self.date_edit.setCalendarPopup(True)
        self.date_edit.dateChanged.connect(self._on_clock_edited)
        date_row.addWidget(self.date_edit)
        btn_now = QPushButton('지금')
        btn_now.setToolTip('현재 날짜와 시각 (KST)')
        btn_now.clicked.connect(self._clock_now)
        date_row.addWidget(btn_now)
        date_row.addStretch(1)
        grid.addLayout(date_row, 0, 1)
        key_label('시각', 1)
        time_row = QHBoxLayout()
        self.time_slider = QSlider(Qt.Horizontal)
        self.time_slider.setRange(0, 24 * 60 - 1)
        self.time_slider.setPageStep(60)
        self.time_slider.valueChanged.connect(self._on_clock_edited)
        time_row.addWidget(self.time_slider, 1)
        self.time_label = QLabel()
        self.time_label.setFixedWidth(100)
        self.time_label.setAlignment(Qt.AlignCenter)
        time_row.addWidget(self.time_label)
        grid.addLayout(time_row, 1, 1)
        key_label('흐름', 2)
        flow_row = QHBoxLayout()
        self.toggles['time_flow'] = make_toggle('시간 흐름', False, self._toggle_time_flow)
        self.toggles['time_flow'].setToolTip('시각을 실제 시간의 배속으로 진행시키며 태양 위치를 계속 적용합니다')
        flow_row.addWidget(self.toggles['time_flow'])
        self.time_speed_combo = DarkComboBox()
        self.time_speed_combo.addItems(['{}×'.format(s) for s in tw.TIME_SPEEDS])
        self.time_speed_combo.setCurrentIndex(tw.TIME_SPEEDS.index(60))
        flow_row.addWidget(self.time_speed_combo)
        flow_row.addStretch(1)
        grid.addLayout(flow_row, 2, 1)
        self._add_weather_rows(grid, tw.SUN_PARAMS, 3)
        key_label('방위 보정', 5)
        self.azimuth_offset = QDoubleSpinBox()
        self.azimuth_offset.setRange(-180.0, 360.0)
        self.azimuth_offset.setDecimals(1)
        self.azimuth_offset.setSuffix('°')
        self.azimuth_offset.setValue(tw.SUN_AZIMUTH_OFFSET)
        self.azimuth_offset.setKeyboardTracking(False)
        self.azimuth_offset.setFixedWidth(100)
        self.azimuth_offset.setToolTip('CARLA 방위각 = 진북 기준 태양 방위 + 보정. 오전(태양이 동쪽)에 그림자가 '
                                       '서쪽으로 지지 않으면 이 값을 바꾸세요')
        self.azimuth_offset.valueChanged.connect(self._on_azimuth_offset)
        grid.addWidget(self.azimuth_offset, 5, 1, Qt.AlignLeft)
        self.sun_hint = QLabel()
        self.sun_hint.setObjectName('hint')
        self.sun_hint.setWordWrap(True)
        grid.addWidget(self.sun_hint, 6, 0, 1, 2)
        pl.addWidget(sun_box)

        for title, params in (('날씨', tw.WEATHER_PARAMS), ('산란 (고급)', tw.SCATTERING_PARAMS)):
            box = QGroupBox(title)
            box_grid = QGridLayout(box)
            box_grid.setHorizontalSpacing(8)
            box_grid.setColumnStretch(1, 1)
            self._add_weather_rows(box_grid, params)
            pl.addWidget(box)
        pl.addStretch(1)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidget(panel)
        return scroll

    def _add_weather_rows(self, grid, params, first_row=0):
        for i, (key, label, low, high, step, decimals, suffix) in enumerate(params):
            name = QLabel(label)
            name.setObjectName('key')
            control = ParamSlider(low, high, step, decimals, suffix)
            control.set_value(self.weather[key])
            control.edited.connect(lambda value, k=key: self._on_weather_edited(k, value))
            grid.addWidget(name, first_row + i, 0)
            grid.addWidget(control, first_row + i, 1)
            self.weather_controls[key] = control

    def _code_row(self, layout):
        row = QHBoxLayout()
        edit = QLineEdit()
        edit.setObjectName('code')
        edit.setReadOnly(True)
        btn = QPushButton('복사')
        btn.clicked.connect(lambda: edit.text() and QApplication.clipboard().setText(edit.text()))
        row.addWidget(edit, 1)
        row.addWidget(btn)
        layout.addLayout(row)
        return edit

    def _build_traffic_panel(self):
        panel = QWidget()
        outer = QVBoxLayout(panel)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        body = QWidget()
        pl = QVBoxLayout(body)
        pl.setContentsMargins(10, 8, 4, 8)
        pl.setSpacing(8)

        self.traffic_status = QLabel('서버에 연결하면 NPC 트래픽을 제어합니다')
        self.traffic_status.setObjectName('hint')
        self.traffic_status.setWordWrap(True)
        pl.addWidget(self.traffic_status)
        self.traffic_subscribe_hint = QLabel(
            '브리지 mode가 subscribe일 때 브리지는 NPC를 스폰하지 않습니다 '
            '(num_vehicles:=0, num_walkers:=0). 디지털 트윈용으로 트래픽 탭 스폰도 권장하지 않습니다.')
        self.traffic_subscribe_hint.setObjectName('hint')
        self.traffic_subscribe_hint.setWordWrap(True)
        self.traffic_subscribe_hint.setStyleSheet('color: #eab308;')
        self.traffic_subscribe_hint.hide()
        pl.addWidget(self.traffic_subscribe_hint)

        ego_box = QGroupBox('ego 차량 autopilot')
        eg = QVBoxLayout(ego_box)
        self.toggles['ego_autopilot'] = make_toggle('ego autopilot', False)
        self.toggles['ego_autopilot'].setToolTip(
            'ego 차량의 CARLA Traffic Manager autopilot을 켜거나 끕니다.\n'
            '브리지 config의 autopilot 값과 별개로 동작합니다.\n'
            '켜져 있는 동안 브리지는 vehicle_control_cmd를 적용하지 않습니다.')
        self.toggles['ego_autopilot'].stateChanged.connect(self._on_ego_autopilot_changed)
        eg.addWidget(self.toggles['ego_autopilot'])
        self.ego_autopilot_status = QLabel(
            '브리지 config와 별개로 ego 차량의 autopilot을 바꿉니다. 서버에 연결한 뒤 사용할 수 있습니다.')
        self.ego_autopilot_status.setObjectName('hint')
        self.ego_autopilot_status.setWordWrap(True)
        eg.addWidget(self.ego_autopilot_status)
        pl.addWidget(ego_box)

        count_box = QGroupBox('수량')
        cg = QGridLayout(count_box)
        cg.addWidget(QLabel('차량'), 0, 0)
        self.traffic_count_vehicles = QLabel('—')
        cg.addWidget(self.traffic_count_vehicles, 0, 1)
        cg.addWidget(QLabel('목표'), 0, 2)
        self.traffic_target_vehicles = QSpinBox()
        self.traffic_target_vehicles.setRange(0, 500)
        self.traffic_target_vehicles.setValue(0)
        cg.addWidget(self.traffic_target_vehicles, 0, 3)
        cg.addWidget(QLabel('보행자'), 1, 0)
        self.traffic_count_walkers = QLabel('—')
        cg.addWidget(self.traffic_count_walkers, 1, 1)
        cg.addWidget(QLabel('목표'), 1, 2)
        self.traffic_target_walkers = QSpinBox()
        self.traffic_target_walkers.setRange(0, 500)
        self.traffic_target_walkers.setValue(0)
        cg.addWidget(self.traffic_target_walkers, 1, 3)
        count_btns = QHBoxLayout()
        self.btn_traffic_refresh = QPushButton('새로고침')
        self.btn_traffic_refresh.setToolTip('서버의 NPC 차량·보행자 목록과 현재 수량을 다시 읽습니다')
        self.btn_traffic_refresh.clicked.connect(lambda: self.worker.request('traffic_list'))
        count_btns.addWidget(self.btn_traffic_refresh)
        self.btn_traffic_set_counts = QPushButton('맞추기')
        self.btn_traffic_set_counts.setObjectName('primary')
        self.btn_traffic_set_counts.setToolTip(
            '목표 수에 맞게 NPC를 추가하거나 제거합니다.\n'
            '부족하면 스폰(아래 행동 값 적용), 남으면 최신 것부터 삭제합니다.\n'
            '대상: role_name autopilot 차량과 보행자')
        self.btn_traffic_set_counts.clicked.connect(self._traffic_set_counts)
        count_btns.addWidget(self.btn_traffic_set_counts)
        self.btn_traffic_clear = QPushButton('전부 제거')
        self.btn_traffic_clear.setToolTip('서버의 autopilot NPC 차량과 보행자·컨트롤러를 모두 제거합니다')
        self.btn_traffic_clear.clicked.connect(self._traffic_clear)
        count_btns.addWidget(self.btn_traffic_clear)
        count_btns.addStretch(1)
        cg.addLayout(count_btns, 2, 0, 1, 4)
        pl.addWidget(count_box)

        behav_box = QGroupBox('행동 (Traffic Manager)')
        bg = QGridLayout(behav_box)
        bg.setColumnStretch(1, 1)
        key = QLabel('목표 속도')
        key.setObjectName('key')
        bg.addWidget(key, 0, 0)
        self.traffic_speed = ParamSlider(tc.SPEED_KMH_MIN, tc.SPEED_KMH_MAX, 1.0, 0, ' km/h')
        self.traffic_speed.set_value(tc.SPEED_KMH_DEFAULT)
        self.traffic_speed.setToolTip(
            'NPC가 유지하려는 절대 속도(km/h).\n'
            'Traffic Manager set_desired_speed로 적용되며, 도로 제한속도 %가 아닙니다.\n'
            '기본 {} km/h'.format(int(tc.SPEED_KMH_DEFAULT)))
        bg.addWidget(self.traffic_speed, 0, 1)
        speed_hint = QLabel('절대 목표 속도 (km/h). 적용 버튼을 눌러야 반영됩니다')
        speed_hint.setObjectName('hint')
        bg.addWidget(speed_hint, 1, 1)
        self.traffic_behavior_controls = {'speed_kmh': self.traffic_speed}
        for i, (bkey, label, low, high, step, decimals, suffix) in enumerate(tc.BEHAVIOR_SLIDERS):
            name = QLabel(label)
            name.setObjectName('key')
            control = ParamSlider(low, high, step, decimals, suffix)
            control.set_value(tc.DEFAULT_BEHAVIOR[bkey])
            bg.addWidget(name, i + 2, 0)
            bg.addWidget(control, i + 2, 1)
            self.traffic_behavior_controls[bkey] = control
        lane_row = QHBoxLayout()
        self.toggles['traffic_lane_change'] = make_toggle('자동 차선변경', True)
        self.toggles['traffic_lane_change'].setToolTip(
            '켜면 TM이 필요 시 차선을 바꿉니다. 끄면 강제 좌/우측만으로 차선변경합니다')
        lane_row.addWidget(self.toggles['traffic_lane_change'])
        lane_row.addStretch(1)
        bg.addLayout(lane_row, len(tc.BEHAVIOR_SLIDERS) + 2, 0, 1, 2)
        self.traffic_vehicle_info = QLabel('차량을 선택하면 이 구간 제한·현재 속도를 표시합니다')
        self.traffic_vehicle_info.setObjectName('hint')
        self.traffic_vehicle_info.setWordWrap(True)
        bg.addWidget(self.traffic_vehicle_info, len(tc.BEHAVIOR_SLIDERS) + 3, 0, 1, 2)
        behav_btns = QHBoxLayout()
        self.btn_traffic_apply_global = QPushButton('전역 적용')
        self.btn_traffic_apply_global.setObjectName('primary')
        self.btn_traffic_apply_global.setToolTip(
            '위 행동 값(목표 속도·차간·무시 %·자동 차선변경)을\n'
            '서버의 모든 autopilot NPC 차량에 적용합니다')
        self.btn_traffic_apply_global.clicked.connect(self._traffic_apply_global)
        behav_btns.addWidget(self.btn_traffic_apply_global)
        self.btn_traffic_apply_actor = QPushButton('선택에 적용')
        self.btn_traffic_apply_actor.setToolTip('목록에서 고른 차량 한 대에만 위 행동 값을 적용합니다')
        self.btn_traffic_apply_actor.clicked.connect(self._traffic_apply_actor)
        behav_btns.addWidget(self.btn_traffic_apply_actor)
        self.btn_traffic_lane_left = QPushButton('강제 좌측')
        self.btn_traffic_lane_left.setToolTip('선택한 차량에 Traffic Manager 강제 좌측 차선변경을 한 번 요청합니다')
        self.btn_traffic_lane_left.clicked.connect(lambda: self._traffic_force_lane(True))
        behav_btns.addWidget(self.btn_traffic_lane_left)
        self.btn_traffic_lane_right = QPushButton('강제 우측')
        self.btn_traffic_lane_right.setToolTip('선택한 차량에 Traffic Manager 강제 우측 차선변경을 한 번 요청합니다')
        self.btn_traffic_lane_right.clicked.connect(lambda: self._traffic_force_lane(False))
        behav_btns.addWidget(self.btn_traffic_lane_right)
        behav_btns.addStretch(1)
        bg.addLayout(behav_btns, len(tc.BEHAVIOR_SLIDERS) + 4, 0, 1, 2)
        pl.addWidget(behav_box)

        list_box = QGroupBox('NPC 목록')
        ll = QVBoxLayout(list_box)
        self.traffic_list = QListWidget()
        self.traffic_list.setMinimumHeight(140)
        self.traffic_list.currentItemChanged.connect(self._traffic_selection_changed)
        ll.addWidget(self.traffic_list)
        list_btns = QHBoxLayout()
        self.btn_traffic_destroy_sel = QPushButton('선택 삭제')
        self.btn_traffic_destroy_sel.setToolTip('목록에서 고른 차량 또는 보행자(컨트롤러 포함)를 서버에서 제거합니다')
        self.btn_traffic_destroy_sel.clicked.connect(self._traffic_destroy_selected)
        list_btns.addWidget(self.btn_traffic_destroy_sel)
        self.btn_traffic_ap_on = QPushButton('Autopilot ON')
        self.btn_traffic_ap_on.setToolTip('선택한 차량을 Traffic Manager autopilot에 다시 등록합니다')
        self.btn_traffic_ap_on.clicked.connect(lambda: self._traffic_set_autopilot(True))
        list_btns.addWidget(self.btn_traffic_ap_on)
        self.btn_traffic_ap_off = QPushButton('Autopilot OFF')
        self.btn_traffic_ap_off.setToolTip('선택한 차량의 autopilot을 끕니다(그 자리에 멈춘 채로 남을 수 있음)')
        self.btn_traffic_ap_off.clicked.connect(lambda: self._traffic_set_autopilot(False))
        list_btns.addWidget(self.btn_traffic_ap_off)
        list_btns.addStretch(1)
        ll.addLayout(list_btns)
        pl.addWidget(list_box)

        spawn_box = QGroupBox('수동 스폰')
        sg = QGridLayout(spawn_box)
        kind_row = QHBoxLayout()
        self.traffic_kind_vehicle = QRadioButton('차량')
        self.traffic_kind_vehicle.setToolTip('스폰 포즈 탭의 포즈에 NPC 차량을 하나 스폰합니다')
        self.traffic_kind_walker = QRadioButton('보행자')
        self.traffic_kind_walker.setToolTip('스폰 포즈 탭의 포즈에 보행자를 하나 스폰하고 랜덤 목적지로 걷게 합니다')
        self.traffic_kind_vehicle.setChecked(True)
        self.traffic_kind_group = QButtonGroup(spawn_box)
        self.traffic_kind_group.addButton(self.traffic_kind_vehicle)
        self.traffic_kind_group.addButton(self.traffic_kind_walker)
        self.traffic_kind_vehicle.toggled.connect(self._traffic_kind_changed)
        kind_row.addWidget(self.traffic_kind_vehicle)
        kind_row.addWidget(self.traffic_kind_walker)
        kind_row.addStretch(1)
        sg.addLayout(kind_row, 0, 0, 1, 2)
        sg.addWidget(QLabel('blueprint'), 1, 0)
        self.traffic_blueprint = DarkComboBox()
        self.traffic_blueprint.setEditable(True)
        self.traffic_blueprint.setToolTip('비우거나 필터에 맞으면 서버 blueprint 중에서 고릅니다')
        sg.addWidget(self.traffic_blueprint, 1, 1)
        self.traffic_pose_label = QLabel('포즈: 스폰 포즈 탭에서 지정')
        self.traffic_pose_label.setObjectName('hint')
        self.traffic_pose_label.setWordWrap(True)
        sg.addWidget(self.traffic_pose_label, 2, 0, 1, 2)
        self.toggles['traffic_spawn_autopilot'] = make_toggle('autopilot', True)
        self.toggles['traffic_spawn_autopilot'].setToolTip(
            '켜면 스폰 직후 TM autopilot과 위 행동 값을 적용합니다. 끄면 그 자리에 정지합니다')
        sg.addWidget(self.toggles['traffic_spawn_autopilot'], 3, 0, 1, 2)
        spawn_hint = QLabel('스폰 직후 위 행동 값(목표 속도 등)을 적용합니다. 보행자는 랜덤 목적지로 걷습니다.')
        spawn_hint.setObjectName('hint')
        spawn_hint.setWordWrap(True)
        sg.addWidget(spawn_hint, 4, 0, 1, 2)
        self.btn_traffic_spawn = QPushButton('스폰')
        self.btn_traffic_spawn.setObjectName('primary')
        self.btn_traffic_spawn.setToolTip(
            '스폰 포즈 탭의 현재 포즈에 선택한 종류(차량/보행자)를 하나 스폰합니다')
        self.btn_traffic_spawn.clicked.connect(self._traffic_manual_spawn)
        sg.addWidget(self.btn_traffic_spawn, 5, 0, 1, 2)
        pl.addWidget(spawn_box)
        pl.addStretch(1)

        scroll.setWidget(body)
        outer.addWidget(scroll)
        return panel

    def _traffic_behavior_settings(self):
        settings = {
            'speed_kmh': self.traffic_speed.value(),
            'auto_lane_change': self.toggles['traffic_lane_change'].isChecked(),
        }
        for key, control in self.traffic_behavior_controls.items():
            if key != 'speed_kmh':
                settings[key] = control.value()
        return settings

    def _traffic_set_counts(self):
        self.worker.request('traffic_set_counts', self.traffic_target_vehicles.value(),
                            self.traffic_target_walkers.value(), self._traffic_behavior_settings())

    def _traffic_clear(self):
        if QMessageBox.question(self, 'NPC 전부 제거',
                                '서버의 autopilot NPC 차량과 보행자를 모두 제거할까요?',
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        self.worker.request('traffic_clear')

    def _traffic_apply_global(self):
        self.worker.request('traffic_apply_global', self._traffic_behavior_settings())

    def _traffic_selected_vehicle_id(self):
        item = self.traffic_list.currentItem()
        if item is None:
            return None
        data = item.data(Qt.UserRole)
        if not data or data.get('kind') != 'vehicle':
            return None
        return data['id']

    def _traffic_apply_actor(self):
        actor_id = self._traffic_selected_vehicle_id()
        if actor_id is None:
            self.log('목록에서 차량을 선택하세요', 'warn')
            return
        self.worker.request('traffic_apply_actor', actor_id, self._traffic_behavior_settings())

    def _traffic_force_lane(self, left):
        actor_id = self._traffic_selected_vehicle_id()
        if actor_id is None:
            self.log('목록에서 차량을 선택하세요', 'warn')
            return
        self.worker.request('traffic_force_lane_change', actor_id, left)

    def _traffic_destroy_selected(self):
        item = self.traffic_list.currentItem()
        if item is None:
            return
        data = item.data(Qt.UserRole)
        if not data:
            return
        if data['kind'] == 'vehicle':
            self.worker.request('traffic_destroy', [data['id']], [], [])
        else:
            controllers = [data['controller_id']] if data.get('controller_id') else []
            self.worker.request('traffic_destroy', [], [data['id']], controllers)

    def _on_ego_autopilot_changed(self, _state):
        enabled = self.toggles['ego_autopilot'].isChecked()
        if self.run_options['transform'].currentText() == 'subscribe' and enabled:
            self.ego_autopilot_status.setText(
                '브리지 mode가 subscribe이면 ego 차량 물리가 꺼져 있어 autopilot을 사용할 수 없습니다.')
            return
        self.worker.role_name = self.role_name()
        self.worker.request('ego_autopilot', enabled)
        value = 'true' if enabled else 'false'
        # Running bridge: stop applying vehicle_control_cmd while autopilot drives, and resume it when off.
        self.runner.run_once(
            'bridge',
            'if ros2 node list 2>/dev/null | grep -qx /carla_simple_bridge; then '
            'ros2 param set /carla_simple_bridge autopilot {}; '
            'else echo "브리지가 실행 중이 아니어서 CARLA의 ego 차량에만 적용했습니다"; fi'.format(value))
        self.ego_autopilot_status.setText(
            'ego autopilot {} 요청'.format('ON' if enabled else 'OFF'))
        self._refresh_run()

    def _traffic_set_autopilot(self, enabled):
        actor_id = self._traffic_selected_vehicle_id()
        if actor_id is None:
            self.log('목록에서 차량을 선택하세요', 'warn')
            return
        self.worker.request('traffic_set_autopilot', actor_id, enabled)

    def _traffic_kind_changed(self):
        kind = 'vehicle' if self.traffic_kind_vehicle.isChecked() else 'walker'
        items = self.traffic_npc_bps.get(kind, [])
        current = self.traffic_blueprint.currentText().strip()
        self.traffic_blueprint.clear()
        self.traffic_blueprint.addItems(items)
        if current:
            self.traffic_blueprint.setCurrentText(current)
        self.toggles['traffic_spawn_autopilot'].setEnabled(kind == 'vehicle')

    def _traffic_manual_spawn(self):
        if self.pose is None:
            self.log('스폰 포즈 탭에서 포즈를 먼저 지정하세요', 'warn')
            return
        pose = dict(self.pose)
        bp = self.traffic_blueprint.currentText().strip()
        if self.traffic_kind_vehicle.isChecked():
            self.worker.request('traffic_spawn_vehicle', pose, bp, self._traffic_behavior_settings(),
                                self.toggles['traffic_spawn_autopilot'].isChecked())
        else:
            self.worker.request('traffic_spawn_walker', pose, bp, None)

    def _traffic_selection_changed(self, current, _previous):
        if current is None:
            self.traffic_vehicle_info.setText('차량을 선택하면 이 구간 제한·현재 속도를 표시합니다')
            self._update_traffic_buttons()
            return
        data = current.data(Qt.UserRole) or {}
        if data.get('kind') == 'vehicle':
            self.traffic_vehicle_info.setText(
                'id {} · {} · 이 구간 제한 {:.0f} km/h · 현재 {:.0f} km/h'.format(
                    data['id'], data['type_id'], data.get('limit_kmh', 0.0), data.get('speed_kmh', 0.0)))
        else:
            self.traffic_vehicle_info.setText('id {} · {} (보행자)'.format(data.get('id'), data.get('type_id')))
        self._update_traffic_buttons()

    def _update_traffic_pose_label(self):
        if not hasattr(self, 'traffic_pose_label'):
            return
        if self.pose is None:
            self.traffic_pose_label.setText('포즈: 스폰 포즈 탭에서 지정')
        else:
            self.traffic_pose_label.setText('포즈: X {:.1f}  Y {:.1f}  Z {:.1f}  yaw {:.0f}°'.format(
                self.pose['x'], self.pose['y'], self.pose['z'], self.pose['yaw']))

    def _update_traffic_buttons(self):
        if not hasattr(self, 'btn_traffic_set_counts'):
            return
        on = self.connected
        for btn in (self.btn_traffic_refresh, self.btn_traffic_set_counts, self.btn_traffic_clear,
                    self.btn_traffic_apply_global, self.btn_traffic_spawn):
            btn.setEnabled(on)
        item = self.traffic_list.currentItem() if hasattr(self, 'traffic_list') else None
        data = item.data(Qt.UserRole) if item is not None else None
        has_vehicle = bool(data and data.get('kind') == 'vehicle')
        has_any = data is not None
        self.btn_traffic_apply_actor.setEnabled(on and has_vehicle)
        self.btn_traffic_lane_left.setEnabled(on and has_vehicle)
        self.btn_traffic_lane_right.setEnabled(on and has_vehicle)
        self.btn_traffic_ap_on.setEnabled(on and has_vehicle)
        self.btn_traffic_ap_off.setEnabled(on and has_vehicle)
        self.btn_traffic_destroy_sel.setEnabled(on and has_any)

    def _fill_traffic_list(self, vehicles, walkers):
        selected_id = None
        selected_kind = None
        item = self.traffic_list.currentItem()
        if item is not None and item.data(Qt.UserRole):
            selected_id = item.data(Qt.UserRole).get('id')
            selected_kind = item.data(Qt.UserRole).get('kind')
        self.traffic_list.blockSignals(True)
        self.traffic_list.clear()
        restore = None
        for vehicle in vehicles:
            text = 'V {}  {}  {}'.format(vehicle['id'], vehicle['type_id'], vehicle.get('role_name', ''))
            entry = QListWidgetItem(text)
            entry.setData(Qt.UserRole, vehicle)
            self.traffic_list.addItem(entry)
            if selected_kind == 'vehicle' and vehicle['id'] == selected_id:
                restore = entry
        for walker in walkers:
            text = 'W {}  {}'.format(walker['id'], walker['type_id'])
            entry = QListWidgetItem(text)
            entry.setData(Qt.UserRole, walker)
            self.traffic_list.addItem(entry)
            if selected_kind == 'walker' and walker['id'] == selected_id:
                restore = entry
        self.traffic_list.blockSignals(False)
        if restore is not None:
            self.traffic_list.setCurrentItem(restore)
        else:
            self._traffic_selection_changed(None, None)

    # ------------------------------------------------------------------ HD maps

    def _georeference(self):
        """(offset, proj) for ShpMap: the server map's once connected, --offset and UTM52N before."""
        return self.georef if self.georef is not None else (tuple(self.args.offset), None)

    def _update_map_rects(self):
        """CARLA bounding boxes of all maps, from the shapefile headers."""
        offset, proj = self._georeference()
        transformer = None
        if proj:
            from pyproj import Transformer  # pylint: disable=import-outside-toplevel
            transformer = Transformer.from_crs(UTM52N_EPSG, proj, always_xy=True)
        self.map_rects = []
        for box in self.map_utm:
            if box is None:
                self.map_rects.append(None)
                continue
            e, n = np.array([box[0], box[2], box[0], box[2]]), np.array([box[1], box[1], box[3], box[3]])
            if transformer is not None:
                e, n = transformer.transform(e, n)
            x, y = np.asarray(e) - offset[0], -(np.asarray(n) - offset[1])
            self.map_rects.append((x.min(), y.min(), x.max(), y.max()))

    def _maps_in_view(self):
        c = self.canvas
        top_left, bottom_right = c.to_world(QPointF(0, 0)), c.to_world(QPointF(c.width(), c.height()))
        x0, y0, x1, y1 = top_left.x(), top_left.y(), bottom_right.x(), bottom_right.y()
        return [i for i, r in enumerate(self.map_rects)
                if r is not None and r[0] <= x1 and r[2] >= x0 and r[1] <= y1 and r[3] >= y0]

    def _distance_to_view(self, index):
        r = self.map_rects[index]
        return math.hypot((r[0] + r[2]) / 2.0 - self.canvas.center.x(), (r[1] + r[3]) / 2.0 - self.canvas.center.y())

    def shown_maps(self):
        """LoadedMaps to draw, the selected one last (on top)."""
        shown = []
        if self.toggles['all_maps'].isChecked():
            shown = [self.extra[i] for i in self._maps_in_view() if i in self.extra]
        return shown + [self.primary]

    def pending_maps(self):
        """Maps in view that are not loaded yet; drawn as dashed outlines."""
        if not self.toggles['all_maps'].isChecked():
            return []
        return [i for i in self._maps_in_view() if i != self.map_index and i not in self.extra and i not in self.failed]

    def nearest_link(self, x, y):
        """nearest_link() of the shown maps around (x, y); the selected map if none is near."""
        margin = 50.0
        best = None
        for m in self.shown_maps():
            r = m.shp.rect
            near = r[0] - margin <= x <= r[2] + margin and r[1] - margin <= y <= r[3] + margin
            if m is not self.primary and not near:
                continue
            link = m.shp.nearest_link(x, y)
            if link is not None and (best is None or link[4] < best[4]):
                best = link
        return best

    def _poll_maps(self):
        changed = False
        try:
            while True:
                index, generation, loaded, error = self.loader.results.get_nowait()
                if index == self.loading:
                    self.loading = None
                if generation != self.generation or index == self.map_index:
                    continue
                if error is not None:
                    self.failed.add(index)
                    self.log('HD 맵을 읽지 못했습니다 ({}): {}'.format(self.maps[index][0], error), 'error')
                    continue
                self.extra[index] = loaded
                changed = True
        except queue.Empty:
            pass
        pending = self.pending_maps()
        if self.loading is None and pending:
            self.loading = min(pending, key=self._distance_to_view)
            self.loader.requests.put((self.loading, self.maps[self.loading][1]) + self._georeference()
                                     + (self.generation,))
        visible = set(self._maps_in_view())
        out_of_view = sorted((i for i in self.extra if i not in visible), key=self._distance_to_view)
        for i in out_of_view[MAX_CACHED_MAPS:]:
            del self.extra[i]
        if changed:
            self._update_layer_toggles()
            self.canvas.update()
        text = '맵 {}개 표시'.format(len(self.shown_maps()))
        if self.loading is not None:
            text += ' · 불러오는 중 ({}개 남음): {}'.format(len(pending), self.maps[self.loading][0].split(' / ')[-1])
        if text != self.maps_label.text():
            self.maps_label.setText(text)
            self.maps_label.setToolTip(text)

    def _all_maps_toggled(self):
        if not self.toggles['all_maps'].isChecked():
            self.extra.clear()
            self.failed.clear()
            self.generation += 1
        self._update_layer_toggles()
        self.canvas.update()

    def _reload_maps(self):
        """After the georeference changed: the selected map now, the others again when in view."""
        self.generation += 1
        self.extra.clear()
        self.failed.clear()
        self._update_map_rects()
        try:
            self.primary = LoadedMap(ShpMap(self.maps[self.map_index][1], *self._georeference()))
        except Exception as e:  # pylint: disable=broad-except
            self.log('HD 맵을 다시 읽지 못했습니다: {}'.format(e), 'error')
        self._update_layer_toggles()
        self.canvas.update()

    def _update_layer_toggles(self):
        present = set(self.primary.shp.layers).union(*(m.shp.layers for m in self.extra.values()))
        for layer in LAYERS:
            self.toggles[layer[0]].setEnabled(layer[0] in present)
            self.toggles[layer[0]].setToolTip('' if layer[0] in present else '표시 중인 HD 맵에 없는 레이어')

    def _change_map(self, index):
        if index == self.map_index:
            return
        label, path = self.maps[index]
        loaded = self.extra.pop(index, None)
        if loaded is None:
            QApplication.setOverrideCursor(Qt.WaitCursor)
            try:
                loaded = LoadedMap(ShpMap(path, *self._georeference()))
            except Exception as e:  # pylint: disable=broad-except
                self.log('HD 맵을 읽지 못했습니다 ({}): {}'.format(label, e), 'error')
                self.map_combo.setCurrentIndex(self.map_index)
                return
            finally:
                QApplication.restoreOverrideCursor()
        if self.toggles['all_maps'].isChecked():
            self.extra[self.map_index] = self.primary
        self.primary = loaded
        self.map_index = index
        self.map_combo.setToolTip(path)
        self._update_layer_toggles()
        self.fit_view()
        self.log('HD 맵: {} (레이어 {}개)'.format(label, len(loaded.shp.layers)), 'ok')

    # ------------------------------------------------------------------ helpers

    def manual_mode(self):
        return self.toggles['manual'].isChecked()

    def role_name(self):
        return self.role_edit.text().strip()

    def log(self, text, level='info'):
        self.log_view.appendHtml('<span style="color:#6b6b7a">{}</span> <span style="color:{}">{}</span>'.format(
            time.strftime('%H:%M:%S'), LOG_COLORS[level], html.escape(text)))

    def _set_connection(self, state, text):
        self.conn_state = state
        self.conn_label.setText('● ' + text)
        self.conn_label.setStyleSheet('color: {}; padding: 0 6px; font-weight: 600;'.format(CONN_COLORS[state]))

    def _update_buttons(self):
        self.btn_teleport.setEnabled(self.connected and self.ego is not None and self.pose is not None)
        self.btn_spawn.setEnabled(self.connected and self.ego is None and self.pose is not None)
        self.btn_center.setEnabled(self.ego is not None)
        has_ego = self.connected and self.ego is not None
        for btn in (self.btn_lights_all, self.btn_lights_none, self.btn_lights_apply, self.btn_lights_read):
            btn.setEnabled(has_ego)
        for check in self.light_checks.values():
            check.setEnabled(has_ego)

    def fit_view(self):
        self.canvas.fit(*self.primary.shp.bounds())

    def center_on_ego(self):
        if self.ego is not None:
            self.canvas.center_on(self.ego['pose']['x'], self.ego['pose']['y'], max(self.canvas.zoom, 4.0))

    def _follow_ego(self):
        if self.toggles['follow'].isChecked() and self.ego is not None:
            self.canvas.center_on(self.ego['pose']['x'], self.ego['pose']['y'])

    def _lights_mask_from_checks(self):
        return sum(bit for name, bit in VEHICLE_LIGHT_FLAGS if self.light_checks[name].isChecked())

    def _sync_light_checks(self, mask):
        mask = int(mask)
        for name, bit in VEHICLE_LIGHT_FLAGS:
            check = self.light_checks[name]
            check.blockSignals(True)
            check.setChecked(bool(mask & bit))
            check.blockSignals(False)
            _apply_control_shadow(check, check.isChecked())

    def _set_lights_status(self, mask, type_id=None):
        text = format_light_state(mask)
        if type_id:
            text = '{} · {}'.format(type_id, text)
        self.lights_status.setText(text)

    def _set_vehicle_lights(self, mask):
        self._sync_light_checks(mask)
        self._set_lights_status(mask, None if self.ego is None else self.ego.get('type_id'))
        self.worker.request('lights_set', int(mask))

    def _apply_vehicle_lights(self):
        self._set_vehicle_lights(self._lights_mask_from_checks())

    # ------------------------------------------------------------------ pose

    def _set_pose(self, pose, source, spawn_index=None, final=True, new_id=True):
        self.pose = pose
        self.pose_source = source
        self.pose_spawn_index = spawn_index
        self._update_traffic_pose_label()
        if new_id:
            self.pose_id += 1
        self.source_label.setText(source)
        for key, edit in self.field_edits.items():
            edit.setText('{:.2f}'.format(pose[key]))
        self.yaml_edit.setText('spawn_point: "{:.2f}, {:.2f}, {:.2f}, {:.2f}, {:.2f}, {:.2f}"'.format(
            *(pose[k] for k in POSE_KEYS)))
        self.index_edit.setText('spawn_point_index: {}'.format(spawn_index) if spawn_index is not None else '')
        self.yaml_edit.setCursorPosition(0)
        if final:
            self._update_buttons()
        self.canvas.update()

    def pick_spawn_point(self, i):
        self._set_pose(dict(zip(POSE_KEYS, self.spawn_points[i])), '스폰 포인트 {}'.format(i), spawn_index=i)
        self.log('스폰 포인트 {} 선택'.format(i))

    def _pose_from_fields(self):
        try:
            values = {key: float(edit.text()) for key, edit in self.field_edits.items()}
        except ValueError:
            self.log('x, y, z, yaw는 숫자여야 합니다', 'warn')
            return
        old = self.pose or {}
        values['roll'] = old.get('roll', 0.0)
        values['pitch'] = old.get('pitch', 0.0)
        self._set_pose(values, '입력값')

    def manual_pose(self, start, end, final):
        """start/end: CARLA QPointF of the press and of the drag end (None without a drag)."""
        x, y = start.x(), start.y()
        yaw = self.pose['yaw'] if self.pose is not None else 0.0
        if end is not None:
            yaw = math.degrees(math.atan2(end.y() - y, end.x() - x))
        link = self.nearest_link(x, y)
        source = '수동'
        if self.toggles['snap'].isChecked():
            if link is not None and link[4] <= SNAP_MAX_DIST:
                x, y, _, yaw, dist = link
                source = '수동, 차로 스냅 ({:.1f} m)'.format(dist)
            else:
                source = '수동, {:.0f} m 안에 A2_LINK 차로 없음'.format(SNAP_MAX_DIST)
        z = (link[2] if link is not None else 0.0) + self.args.z_clearance
        if final:
            source += ', z: SHP' + (' (서버 노면 조회 중)' if self.connected else '')
        self._set_pose({'x': x, 'y': y, 'z': z, 'roll': 0.0, 'pitch': 0.0, 'yaw': yaw}, source, final=final)
        if final and self.connected:
            self.worker.request('ground', self.pose_id, x, y, z - self.args.z_clearance)

    # ------------------------------------------------------------------ actions

    def connect(self):
        try:
            port = int(self.port_edit.text())
        except ValueError:
            self.log('port는 숫자여야 합니다', 'warn')
            return
        self._set_connection('connecting', '연결 중')
        self.worker.request('connect', self.host_edit.text().strip(), port)

    def _connect_server_host(self):
        """Remote client: probe dial-target mux (8555) and RTSP (8554)."""
        host = self._server_host()
        dial_label = self._dial_host_label()
        if not host:
            self.log('{}를 입력하세요'.format(dial_label), 'warn')
            return
        parts = []
        ok_any = False
        for port, label in ((8555, 'mux'), (8554, 'RTSP')):
            try:
                with socket.create_connection((host, port), timeout=2.0):
                    parts.append('{}:{} {} OK'.format(host, port, label))
                    ok_any = True
            except OSError as e:
                parts.append('{}:{} {} FAIL ({})'.format(host, port, label, e))
        self.log('{} Connect: {}'.format(dial_label, '; '.join(parts)),
                 'ok' if ok_any else 'warn')

    def _teleport(self):
        if self.ego is not None and self.pose is not None:
            self.worker.request('teleport', self.ego['id'], dict(self.pose))

    def _spawn(self):
        if self.pose is not None:
            self.worker.request('spawn', self.role_name(), self.blueprint_combo.currentText().strip(), dict(self.pose))

    def _on_role_changed(self, _text):
        self.worker.role_name = self.role_name()

    # ------------------------------------------------------------------ run tab

    def _command(self, cid):
        """Command line of a card from the current options, or None with the reason."""
        host = self._normalize_host(self.host_edit.text())
        port = self.port_edit.text().strip()
        if cid == 'bridge' and self._bridge_role_remote() and not self._carla_running():
            return None, 'CARLA running=N: 이 PC에서는 bridge를 띄우지 않습니다 (RTSP stream만)'
        if cid == 'rtsp_stream' and not self._bridge_role_remote():
            return None, 'Case A(CARLA client control): RTSP stream은 쓰지 않습니다. Bridge role을 Remote Connection으로'
        if cid != 'rtsp_stream' and (not host or not port.isdigit()):
            return None, 'CARLA host와 port(숫자)를 입력하세요'
        o = self.run_options
        q = shlex.quote
        role = self.role_name()
        launch = 'ros2 launch kiapi_carla_bridge '
        params = 'params_file:=' + q(self._selected_config_path())
        if cid == 'bridge':
            remote = self._bridge_role_remote()
            use_rtsp = remote or self._is_rtsp_broadcast()
            if remote and not self._is_rtsp_broadcast():
                return None, 'Remote Connection: 실행 탭 param을 wired_rtsp_broadcast로 고르세요'
            if not host or not port.isdigit():
                return None, 'CARLA host와 port(숫자)를 입력하세요'
            # Case A: host:= CARLA host. Remote+server+Y: local CARLA → 127.0.0.1 when RTSP.
            bridge_host = '127.0.0.1' if (use_rtsp and not self._mux_is_client()) else host
            if use_rtsp and self._mux_is_client() and self._is_loopback_host(host):
                bridge_host = '127.0.0.1'
            parts = [launch + 'kiapi_carla_bridge.launch.xml', params,
                     'host:=' + q(bridge_host), 'port:=' + port]
            if role:
                parts.append('role_name:=' + q(role))
            parts += ['tracking_camera:=false', 'gui:=false'] + self._mode_args()
            if o['transform'].currentText() == 'subscribe':
                parts += ['num_vehicles:=0', 'num_walkers:=0']
            if o['from_spawn'].isChecked() and self.pose_spawn_index is not None:
                parts.append('spawn_point_index:={}'.format(self.pose_spawn_index))
            ego_autopilot = (self.toggles['ego_autopilot'].isChecked()
                             and o['transform'].currentText() != 'subscribe')
            parts.append('autopilot:={}'.format('true' if ego_autopilot else 'false'))
            if remote and self._mux_is_client():
                server = self._server_host()
                if not server:
                    return None, 'Mode client: {}를 입력하세요'.format(self._dial_host_label())
                parts += ['mux_mode:=connect', 'mux_host:=' + q(server), 'rtsp_url_host:=' + q(server)]
            elif remote and self._mux_is_server():
                parts += ['mux_mode:=listen']
        elif cid == 'rtsp_stream':
            stream_path = bridge_config_path(o['stream_vehicle'].currentText(),
                                             o['stream_param'].currentText() or 'wireless_rtsp_stream')
            if not os.path.isfile(stream_path):
                return None, 'stream config가 없습니다: {}'.format(stream_path)
            parts = [launch + 'kiapi_carla_rtsp_stream.launch.xml',
                     'params_file:=' + q(stream_path)]
            if self._mux_is_server():
                # Remote + server + CARLA N (or Y without bridge here): listen locally.
                parts += ['mux_mode:=listen', 'rtsp_host:=127.0.0.1']
            elif self._mux_is_client():
                server = self._server_host()
                if not server:
                    return None, 'Mode client: {}를 입력하세요'.format(self._dial_host_label())
                if self._carla_running():
                    return None, (
                        'Remote + client + CARLA Y: bridge가 dial 합니다. '
                        'RTSP stream은 Mode server + CARLA N PC에서 실행하세요')
                parts.append('host:=' + q(server))
            else:
                return None, 'Remote Connection + Mode를 확인하세요'
        elif cid == 'tracking':
            parts = [launch + 'kiapi_carla_tracking_camera.launch.xml', params, 'host:=' + q(host), 'port:=' + port]
            if role:
                parts.append('role_name:=' + q(role))
            parts.append('view:=' + o['view'].currentText())
            parts += ['{}:={}'.format(k, _num(v)) for k, v in self.view_values['tracking'].items()]
        elif cid == 'guest':
            guest_path = self._guest_config_path()
            if not os.path.isfile(guest_path):
                return None, '게스트 config가 없습니다: {}'.format(guest_path)
            parts = [launch + 'kiapi_carla_bridge.launch.xml', 'operation_mode:=guest',
                     'params_file:=' + q(guest_path), 'host:=' + q(host), 'port:=' + port]
            guest_role = o['guest_role_name'].text().strip()
            if not guest_role:
                return None, '게스트 차량의 CARLA role_name을 입력하세요'
            if guest_role == (role or 'ego_vehicle'):
                return None, "게스트 차량의 CARLA role_name '{}'이 호스트 차량의 role_name과 같습니다".format(guest_role)
            parts.append('role_name:=' + q(guest_role))
            parts += self._guest_mode_args()
            if o['guest_transform'].currentText() == 'subscribe':
                parts += ['num_vehicles:=0', 'num_walkers:=0']
            parts.append('tracking_camera:=false')
        elif cid == 'teleop_display':
            config = o['teleop_config'].text().strip()
            if not config:
                return None, 'display config 파일을 입력하세요'
            parts = [launch + 'kiapi_carla_teleop_display.launch.xml', params, 'host:=' + q(host), 'port:=' + port,
                     'display_config_file:=' + q(config),
                     'camera_mode:=' + o['camera_mode'].currentText(),
                     'camera_target_id:={}'.format(o['camera_target_id'].value()),
                     'camera_view:=' + o['camera_view'].currentText()]
            parts += ['{}:={}'.format(k, _num(v)) for k, v in self.view_values['teleop_display'].items()]
        elif cid == 'autoware_display':
            config = o['aw_config'].text().strip()
            if not config:
                return None, 'display config 파일을 입력하세요'
            parts = [launch + 'kiapi_carla_autoware_display.launch.xml', params, 'host:=' + q(host), 'port:=' + port,
                     'display_config_file:=' + q(config),
                     'map_frame:=' + o['aw_map_frame'].currentText(),
                     'camera_mode:=' + o['aw_camera_mode'].currentText(),
                     'camera_view:=' + o['aw_camera_view'].currentText()]
            parts += ['{}:={}'.format(k, _num(v)) for k, v in self.view_values['autoware_display'].items()]
        elif cid == 'net_check':
            parts = ['ros2 run kiapi_carla_bridge carla_net_check_010', '--host', q(host), '--port', port]
            if o['stream'].isChecked():
                parts.append('--stream')
        else:
            blueprint = self.blueprint_combo.currentText().strip()
            if not blueprint:
                return None, 'EGO 차량의 blueprint를 고르세요'
            parts = ['ros2 run kiapi_carla_bridge carla_vehicle_info_010', '--host', q(host), '--port', port,
                     '--filter', q(blueprint)]
            if o['no_drive'].isChecked():
                parts.append('--no-drive')
        return ' '.join(parts), None

    def _toggle_command(self, cid):
        self._select_card(cid)
        st = self.runner.snapshot()[cid]
        title = self.cards[cid].findChild(QLabel, 'cardTitle').text()
        if st['state'] in (pr.STARTING, pr.RUNNING):
            if not st['owned'] and st['external_pids']:
                reply = QMessageBox.question(
                    self, '외부 프로세스 종료', '{}는 GUI 밖에서 실행됐습니다 (pid {}). 종료할까요?'.format(
                        title, ', '.join(map(str, st['external_pids']))),
                    QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
                if reply != QMessageBox.Yes:
                    return
            self.runner.stop(cid)
        elif st['state'] in (pr.OFF, pr.FAILED):
            if cid == 'bridge' and self.ego is not None and self.run_options['operation'].currentText() == 'own':
                reply = QMessageBox.question(
                    self, '브리지 시작', "role_name '{}' 차량(id {})이 이미 있습니다. attach로 이어받을까요?\n"
                    '아니요를 누르면 브리지가 차량을 새로 스폰합니다.'.format(self.role_name(), self.ego['id']),
                    QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel, QMessageBox.Yes)
                if reply == QMessageBox.Cancel:
                    return
                if reply == QMessageBox.Yes:
                    self.run_options['operation'].setCurrentText('attach')
            use_rtsp = self._bridge_role_remote() or self._is_rtsp_broadcast()
            if cid == 'bridge' and use_rtsp and self._carla_running():
                if self._mux_is_client():
                    server = self._server_host()
                    self.log('Remote Connection / Mode client: mux/RTSP dial → {} '
                             '(MediaMTX must run on server with stream)'.format(server))
                    if self._is_loopback_host(server) and not self._ensure_mediamtx():
                        return
                elif self._mux_is_server():
                    if not self._ensure_mediamtx():
                        return
                    self.log('Remote Connection / Mode server: RTSP/mux listen '
                             '(host:=127.0.0.1, MediaMTX :8554)')
            if cid == 'rtsp_stream' and self._mux_is_server():
                # Show busy on the switch while MediaMTX starts (otherwise toggle looks stuck).
                self.cards[cid].switch.set_state(False, True)
                QApplication.processEvents()
                if not self._ensure_mediamtx():
                    QMessageBox.warning(
                        self, title,
                        'MediaMTX(:8554)를 기동하지 못했습니다.\n'
                        'Mode server는 로컬 MediaMTX가 필요합니다.\n'
                        'mediamtx를 PATH에 두거나:\n'
                        '  scripts/docker_run_compose.sh mediamtx')
                    self._refresh_run()
                    return
                self.log('RTSP stream / Mode server: MediaMTX :8554 + mux listen')
            command, error = self._command(cid)
            if command is None:
                self.log('{}: {}'.format(title, error), 'warn')
                QMessageBox.warning(self, title, error)
                self._refresh_run()
                return
            self.runner.start(cid, command)
            self.log('{} 시작: {}'.format(title, command))
            if self._moves_spectator(cid):
                self._warn_spectator_users(self.runner.snapshot(), cid)
        self._refresh_run()

    def _moves_spectator(self, cid):
        """Whether the node of card cid follows a vehicle with the spectator (by the card's camera option)."""
        if cid == 'tracking':
            return self.run_options['view'].currentText() != 'free'
        if cid in DISPLAY_CAMERAS:
            return self.run_options[DISPLAY_CAMERAS[cid][1]].currentText() in ('vehicle', 'infra', 'ego')
        return False

    def _warn_spectator_users(self, snapshot, cid):
        """Note on card cid when another running node also moves the spectator."""
        if cid != 'tracking' and snapshot['tracking']['state'] in ACTIVE_STATES and self._moves_spectator('tracking'):
            self.runner.note(cid, '경고: 트래킹 카메라도 실행 중이라 서버 화면(spectator)을 서로 덮어씁니다. '
                                  '트래킹 카메라를 끄거나 view를 free로 두세요')
        for other, (_, mode_key, _, _, _) in DISPLAY_CAMERAS.items():
            if other != cid and snapshot[other]['state'] in ACTIVE_STATES and self._moves_spectator(other):
                title = self.cards[other].findChild(QLabel, 'cardTitle').text()
                self.runner.note(cid, '경고: {} 노드가 서버 화면(spectator)을 움직이는 중입니다 (camera {}). '
                                      '그 카드의 camera를 바꾸세요'.format(title, self.run_options[mode_key].currentText()))

    # ------------------------------------------------------------------ camera views

    def _view_of(self, cid):
        key = 'view' if cid == 'tracking' else DISPLAY_CAMERAS[cid][2]
        return self.run_options[key].currentText()

    @staticmethod
    def _prefer_combo(box, preferred):
        """Select preferred if present, otherwise leave the current item."""
        if preferred and box.findText(preferred) >= 0:
            box.setCurrentText(preferred)

    def _fill_bridge_params(self, prefer=None):
        """Fill the param combo for the current vehicle folder."""
        vehicle = self.run_options['vehicle'].currentText()
        box = self.run_options['param']
        params = list_bridge_params(vehicle) if vehicle else []
        previous = prefer or box.currentText()
        box.blockSignals(True)
        box.clear()
        box.addItems(params)
        if previous and box.findText(previous) >= 0:
            box.setCurrentText(previous)
        elif box.findText('default') >= 0:
            box.setCurrentText('default')
        box.blockSignals(False)

    def _on_bridge_vehicle_changed(self, _vehicle):
        """Refresh param list when the vehicle folder changes."""
        self._fill_bridge_params()
        self._load_view_defaults()
        self._load_mode_defaults()

    def _fill_guest_params(self, prefer=None):
        """Fill the guest config combo for the current guest vehicle folder."""
        vehicle = self.run_options['guest_vehicle'].currentText()
        box = self.run_options['guest_param']
        params = list_bridge_params(vehicle) if vehicle else []
        previous = prefer or box.currentText()
        box.blockSignals(True)
        box.clear()
        box.addItems(params)
        if previous and box.findText(previous) >= 0:
            box.setCurrentText(previous)
        else:
            guest_params = [name for name in params if name.endswith('_guest')]
            if guest_params:
                box.setCurrentText(guest_params[0])
            elif box.findText('default') >= 0:
                box.setCurrentText('default')
        box.blockSignals(False)

    def _on_guest_vehicle_changed(self, _vehicle):
        self._fill_guest_params()
        self._load_guest_mode_defaults()

    def _guest_config_path(self):
        return bridge_config_path(self.run_options['guest_vehicle'].currentText(),
                                  self.run_options['guest_param'].currentText() or 'default')

    def _load_guest_mode_defaults(self):
        """Guest card mode selections from the mode block of the chosen guest config."""
        o = self.run_options
        try:
            mode = load_bridge_config(self._guest_config_path()).get('mode') or {}
        except Exception:  # pylint: disable=broad-except
            mode = {}
        subscribe = mode.get('subscribe') or {}
        publish = mode.get('publish') or {}
        truth = str(((publish.get('evaluate') or {}).get('truth_source') or 'direct')).strip().lower()
        if truth == 'carla':
            truth = 'direct'
        found = {'guest_transform': (mode.get('transform'), TRANSFORM_MODES, 'publish'),
                 'guest_publish': (publish.get('select'), PUBLISH_MODES, 'direct'),
                 'guest_subscribe': (subscribe.get('select'), SUBSCRIBE_SOURCES, 'autoware'),
                 'guest_truth_source': (truth, EVALUATE_TRUTH_SOURCES, 'direct')}
        self.guest_mode_defaults = {}
        for key, (value, items, default) in found.items():
            value = str(value if value is not None else default).strip().lower()
            self.guest_mode_defaults[key] = value if value in items else default
            combo = o[key]
            combo.blockSignals(True)
            combo.setCurrentText(self.guest_mode_defaults[key])
            combo.blockSignals(False)
        try:
            self.guest_mode_defaults['guest_vehicle_id'] = int((subscribe.get('teleop') or {}).get('vehicle_id', 1))
        except (TypeError, ValueError):
            self.guest_mode_defaults['guest_vehicle_id'] = 1
        o['guest_vehicle_id'].blockSignals(True)
        o['guest_vehicle_id'].setValue(self.guest_mode_defaults['guest_vehicle_id'])
        o['guest_vehicle_id'].blockSignals(False)
        self._refresh_run()

    def _guest_mode_args(self):
        """Launch arguments of the guest card mode selections."""
        o = self.run_options
        transform = o['guest_transform'].currentText()
        args = ['transform_mode:={}'.format(transform)]
        if transform == 'publish':
            args.append('publish_mode:={}'.format(o['guest_publish'].currentText()))
            if o['guest_publish'].currentText() == 'evaluate':
                args.append('truth_source:={}'.format(o['guest_truth_source'].currentText()))
        elif transform == 'subscribe':
            args.append('subscribe_source:={}'.format(o['guest_subscribe'].currentText()))
            if o['guest_subscribe'].currentText() == 'teleop':
                args.append('vehicle_id:={}'.format(o['guest_vehicle_id'].value()))
        return args

    def _update_guest_mode_visibility(self):
        o = self.run_options
        transform = o['guest_transform'].currentText()
        self._set_option_visible(o['guest_publish'], transform == 'publish')
        self._set_option_visible(o['guest_truth_source'],
                                 transform == 'publish' and o['guest_publish'].currentText() == 'evaluate')
        self._set_option_visible(o['guest_subscribe'], transform == 'subscribe')
        self._set_option_visible(o['guest_vehicle_id'],
                                 transform == 'subscribe' and o['guest_subscribe'].currentText() == 'teleop')

    def _on_stream_vehicle_changed(self, _vehicle):
        """Refresh stream param list when the stream card vehicle folder changes."""
        vehicle = self.run_options['stream_vehicle'].currentText()
        box = self.run_options['stream_param']
        previous = box.currentText()
        params = list_stream_params(vehicle) if vehicle else ['wireless_rtsp_stream']
        box.blockSignals(True)
        box.clear()
        box.addItems(params or ['wireless_rtsp_stream'])
        if previous and box.findText(previous) >= 0:
            box.setCurrentText(previous)
        elif box.findText('wireless_rtsp_stream') >= 0:
            box.setCurrentText('wireless_rtsp_stream')
        box.blockSignals(False)

    def _selected_config_path(self):
        """Absolute path of config/010/<vehicle>/<param>.yaml chosen in the run tab."""
        return bridge_config_path(self.run_options['vehicle'].currentText(),
                                  self.run_options['param'].currentText())

    def _is_rtsp_broadcast(self):
        """True when the bridge card param is RTSP broadcast (CARLA PC)."""
        param = self.run_options['param'].currentText()
        if param == 'wired_rtsp_broadcast' or param.endswith('_broadcast'):
            return True
        try:
            config = load_bridge_config(self._selected_config_path())
        except Exception:  # pylint: disable=broad-except
            return False
        rtsp = config.get('rtsp')
        return isinstance(rtsp, dict) and bool(rtsp.get('enable'))

    @staticmethod
    def _mediamtx_listening():
        try:
            with socket.create_connection(('127.0.0.1', 8554), timeout=0.3):
                return True
        except OSError:
            return False

    def _wait_mediamtx(self, attempts=40):
        """Poll :8554 until MediaMTX accepts connections."""
        for _ in range(attempts):
            if self._mediamtx_listening():
                return True
            time.sleep(0.25)
            QApplication.processEvents()
        return False

    def _ensure_mediamtx(self):
        """Start MediaMTX if nothing listens on :8554. Prefer local binary, then docker."""
        if self._mediamtx_listening():
            return True
        scripts = package_scripts_dir()
        yml = os.path.normpath(os.path.join(scripts, '..', 'docker', 'mediamtx.yml'))
        mediamtx_bin = shutil.which('mediamtx')
        if not mediamtx_bin:
            for candidate in (os.path.expanduser('~/.local/bin/mediamtx'),
                              '/usr/local/bin/mediamtx'):
                if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
                    mediamtx_bin = candidate
                    break
        if mediamtx_bin:
            cmd = [mediamtx_bin, yml] if os.path.isfile(yml) else [mediamtx_bin]
            self.log('MediaMTX(:8554) 기동: {}'.format(' '.join(cmd)))
            try:
                with open('/tmp/kiapi_mediamtx.log', 'ab') as logf:
                    subprocess.Popen(  # pylint: disable=consider-using-with
                        cmd, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
            except OSError as e:
                self.log('MediaMTX 기동 실패: {}'.format(e), 'warn')
                return False
            if self._wait_mediamtx():
                return True
            self.log('MediaMTX를 시작했지만 :8554에 연결되지 않습니다 '
                     '(log: /tmp/kiapi_mediamtx.log)', 'warn')
            return False
        script = os.path.join(scripts, 'docker_run_compose.sh')
        if not os.path.isfile(script):
            self.log('MediaMTX(:8554)가 없고 mediamtx 바이너리/{} 도 없습니다. '
                     'mediamtx 설치 또는 scripts/docker_run_compose.sh mediamtx'.format(script), 'warn')
            return False
        self.log('MediaMTX(:8554) 기동: {} mediamtx'.format(script))
        try:
            completed = subprocess.run(  # pylint: disable=subprocess-run-check
                [script, 'mediamtx'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=120)
        except (OSError, subprocess.TimeoutExpired) as e:
            self.log('MediaMTX 기동 실패: {}'.format(e), 'warn')
            return False
        if completed.returncode != 0:
            self.log('MediaMTX 기동 실패 (exit {}): {}'.format(
                completed.returncode, (completed.stdout or '').strip()[-500:]), 'warn')
            return False
        if self._wait_mediamtx():
            return True
        self.log('MediaMTX를 시작했지만 :8554에 연결되지 않습니다. '
                 'scripts/docker_run_compose.sh mediamtx 를 확인하세요', 'warn')
        return False

    def _read_view_defaults(self):
        """(view values, {'view', 'camera_view'}) of the config chosen in the run tab."""
        path = self._selected_config_path()
        values = dict(VIEW_DEFAULTS)
        views = {'view': 'chase', 'camera_view': 'chase'}
        try:
            config = load_bridge_config(path)
        except Exception as e:  # pylint: disable=broad-except
            self.log('시점 기본값: {}을 읽지 못해 코드 기본값을 씁니다 ({})'.format(path, e), 'warn')
            return values, views
        missing = []
        for key in VIEW_DEFAULTS:
            if key not in config:
                missing.append(key)
                continue
            error = view_param_error(key, config[key])
            if error:
                self.log('시점 기본값 {}: {}, 코드 기본값 {}을 씁니다'.format(
                    os.path.basename(path), error, VIEW_DEFAULTS[key]), 'warn')
            else:
                values[key] = float(config[key])
        for key, allowed in (('view', TRACKING_VIEWS), ('camera_view', ('chase', 'top'))):
            value = str(config.get(key, views[key])).strip().lower()
            if value in allowed:
                views[key] = value
            else:
                self.log('시점 기본값 {}: {}={}는 {} 중 하나여야 합니다'.format(
                    os.path.basename(path), key, value, ', '.join(allowed)), 'warn')
        if missing:
            self.log('시점 기본값 {}에 {}가 없어 코드 기본값을 씁니다'.format(os.path.basename(path), ', '.join(missing)),
                     'warn')
        return values, views

    def _load_view_defaults(self):
        """Values and views of the camera cards from the chosen config; running nodes keep theirs until
        restarted."""
        values, views = self._read_view_defaults()
        for cid, key, view_key in (('tracking', 'view', 'view'), ('teleop_display', 'camera_view', 'camera_view'),
                                   ('autoware_display', 'camera_view', 'aw_camera_view')):
            self.view_values[cid] = dict(values)
            combo = self.run_options[view_key]
            combo.blockSignals(True)
            combo.setCurrentText(views[key])
            combo.blockSignals(False)
            self._update_view_label(cid)
        self._refresh_run()

    def _load_mode_defaults(self):
        """Bridge card mode selections from the mode block of the chosen config."""
        o = self.run_options
        path = self._selected_config_path()
        try:
            mode = load_bridge_config(path).get('mode') or {}
        except Exception:  # pylint: disable=broad-except
            mode = {}  # _read_view_defaults already logged the unreadable file
        subscribe = mode.get('subscribe') or {}
        publish = mode.get('publish') or {}
        truth = str(((publish.get('evaluate') or {}).get('truth_source') or 'direct')).strip().lower()
        if truth == 'carla':
            truth = 'direct'
        found = {'operation': mode.get('operation'), 'transform': mode.get('transform'),
                 'publish': publish.get('select'), 'subscribe': subscribe.get('select'),
                 'truth_source': truth}
        items = {'operation': BRIDGE_OPERATIONS, 'transform': TRANSFORM_MODES, 'publish': PUBLISH_MODES,
                 'subscribe': SUBSCRIBE_SOURCES, 'truth_source': EVALUATE_TRUTH_SOURCES}
        for key, default, _ in BRIDGE_MODE_OPTIONS:
            value = str(found[key] if found[key] is not None else default).strip().lower()
            self.mode_defaults[key] = value if value in items[key] else default
            combo = o[key]
            combo.blockSignals(True)
            combo.setCurrentText(self.mode_defaults[key])
            combo.blockSignals(False)
        truth = str(found['truth_source'] or 'direct').strip().lower()
        self.mode_defaults['truth_source'] = truth if truth in EVALUATE_TRUTH_SOURCES else 'direct'
        o['truth_source'].blockSignals(True)
        o['truth_source'].setCurrentText(self.mode_defaults['truth_source'])
        o['truth_source'].blockSignals(False)
        try:
            self.mode_defaults['vehicle_id'] = int((subscribe.get('teleop') or {}).get('vehicle_id', 1))
        except (TypeError, ValueError):
            self.mode_defaults['vehicle_id'] = 1
        o['vehicle_id'].blockSignals(True)
        o['vehicle_id'].setValue(self.mode_defaults['vehicle_id'])
        o['vehicle_id'].blockSignals(False)
        frame = str((subscribe.get('autoware') or {}).get('map_frame', 'osm')).strip().lower()
        o['aw_map_frame'].blockSignals(True)
        o['aw_map_frame'].setCurrentText(frame if frame in SUBSCRIBE_MAP_FRAMES else 'osm')
        o['aw_map_frame'].blockSignals(False)
        self._refresh_run()

    def _mode_args(self):
        """Launch arguments of the bridge card mode selections that differ from the vehicle config."""
        o = self.run_options
        selected = {key: o[key].currentText() for key, _, _ in BRIDGE_MODE_OPTIONS}
        selected['vehicle_id'] = o['vehicle_id'].value()
        used = ['operation', 'transform']
        if selected['transform'] == 'publish':
            used.append('publish')
        elif selected['transform'] == 'subscribe':
            used.append('subscribe')
            if selected['subscribe'] == 'teleop':
                used.append('vehicle_id')
        names = {'operation': 'operation_mode', 'transform': 'transform_mode', 'publish': 'publish_mode',
                 'subscribe': 'subscribe_source', 'vehicle_id': 'vehicle_id'}
        args = ['{}:={}'.format(names[key], selected[key]) for key in used if selected[key] != self.mode_defaults[key]]
        if (selected['transform'] == 'publish' and o['publish'].currentText() == 'evaluate' and
                o['truth_source'].currentText() != self.mode_defaults.get('truth_source', 'direct')):
            args.append('truth_source:={}'.format(o['truth_source'].currentText()))
        return args

    @staticmethod
    def _set_option_visible(widget, visible):
        widget.setVisible(visible)
        label = getattr(widget, '_card_label', None)
        if label is not None:
            label.setVisible(visible)

    def _update_bridge_mode_visibility(self):
        """1) mode always · 2) publish: vehicle+TF · 3) subscribe: source(+ID) and display-only hint."""
        o = self.run_options
        transform = o['transform'].currentText()
        is_publish = transform == 'publish'
        is_subscribe = transform == 'subscribe'
        # Bridge ego config for publish / subscribe / none (display-only uses the other cards).
        needs_ego = transform in ('publish', 'subscribe', 'none')
        self._set_option_visible(o['vehicle'], needs_ego)
        self._set_option_visible(o['param'], needs_ego)
        self._set_option_visible(o['publish'], is_publish)
        self._set_option_visible(o['truth_source'], is_publish and o['publish'].currentText() == 'evaluate')
        self._set_option_visible(o['subscribe'], is_subscribe)
        self._set_option_visible(o['vehicle_id'],
                                 is_subscribe and o['subscribe'].currentText() == 'teleop')
        self._set_option_visible(o['subscribe_hint'], is_subscribe)
        self._set_option_visible(o['operation'], needs_ego)
        self._set_option_visible(o['from_spawn'], needs_ego)
        if hasattr(self, 'traffic_subscribe_hint'):
            self.traffic_subscribe_hint.setVisible(is_subscribe)

    def _update_view_label(self, cid):
        v = self.view_values[cid]
        view = self._view_of(cid)
        if view == 'chase':
            text = '거리 {:.1f} m · 높이 {:.1f} m · pitch {:.0f}° · 회전 {:.0f}°'.format(
                v['chase_distance'], v['chase_height'], v['chase_pitch'], v['view_yaw_offset'])
        elif view == 'top':
            text = '높이 {:.1f} m · 회전 {:.0f}°'.format(v['top_height'], v['view_yaw_offset'])
        else:
            text = '자유 카메라: 시점 조정 없음'
        self.view_labels[cid].setText(text)

    def _adjust_view(self, cid, action, sign):
        if action == 'reset':
            self.view_values[cid] = self._read_view_defaults()[0]
        else:
            v = self.view_values[cid]
            view = self._view_of(cid)
            move = self.run_options[cid + '_move_step'].value() * sign
            turn = self.run_options[cid + '_turn_step'].value() * sign
            if action == 'orbit':
                v['view_yaw_offset'] = (v['view_yaw_offset'] + turn + 180.0) % 360.0 - 180.0
            elif action == 'height' and view == 'chase':
                v['chase_height'] = max(0.0, v['chase_height'] + move)
            elif action == 'zoom' and view == 'chase':
                v['chase_distance'] = max(0.0, v['chase_distance'] + move)
            elif action in ('height', 'zoom'):
                v['top_height'] = max(MIN_TOP_HEIGHT, v['top_height'] + move)
            elif action == 'pitch':
                v['chase_pitch'] = max(-PITCH_LIMIT, min(PITCH_LIMIT, v['chase_pitch'] + turn))
            for key in v:
                v[key] = round(v[key], 3)
        self._update_view_label(cid)
        self.view_timers[cid].start()

    def _apply_view(self, cid):
        """View values (and the tracking view) to the running node of the card (ros2 param load)."""
        if self.runner.snapshot()[cid]['state'] not in (pr.STARTING, pr.RUNNING):
            return
        params = dict(self.view_values[cid])
        if cid == 'tracking':
            params['view'] = self._view_of(cid)
        node = TRACKING_NODE if cid == 'tracking' else DISPLAY_CAMERAS[cid][0]
        fd, path = tempfile.mkstemp(prefix='camera_view_', suffix='.yaml')
        with os.fdopen(fd, 'w') as f:
            f.write('{}:\n  ros__parameters:\n'.format(node))
            for key, value in params.items():
                f.write('    {}: {}\n'.format(key, '"{}"'.format(value) if isinstance(value, str) else _num(value)))
        self.runner.run_once(cid, 'ros2 param load {} {}'.format(node, shlex.quote(path)),
                             on_done=lambda: os.remove(path))

    def _on_tracking_view_changed(self, view):
        self._update_view_label('tracking')
        timer = self.view_timers['tracking']
        if view == 'free':
            # Release the spectator before the buttons move it.
            timer.stop()
            self._apply_view('tracking')
        else:
            timer.start()
        self._refresh_run()

    def _apply_camera(self, cid):
        """Camera mode (target) and view of a display card to its running node (ros2 param load)."""
        self._select_card(cid)
        snapshot = self.runner.snapshot()
        if snapshot[cid]['state'] not in (pr.STARTING, pr.RUNNING):
            self.runner.note(cid, '노드가 실행 중이 아니라 카메라 설정을 적용하지 않았습니다')
            return
        o = self.run_options
        node, mode_key, view_key, _, _ = DISPLAY_CAMERAS[cid]
        mode = o[mode_key].currentText()
        if mode not in ('none', 'manual'):
            self._warn_spectator_users(snapshot, cid)
        lines = ['camera_mode: "{}"'.format(mode), 'camera_view: "{}"'.format(o[view_key].currentText())]
        if cid == 'teleop_display':
            lines.append('camera_target_id: {}'.format(o['camera_target_id'].value()))
        fd, path = tempfile.mkstemp(prefix='display_camera_', suffix='.yaml')
        with os.fdopen(fd, 'w') as f:
            f.write('{}:\n  ros__parameters:\n'.format(node) + ''.join('    {}\n'.format(line) for line in lines))
        self.runner.run_once(cid, 'ros2 param load {} {}'.format(node, shlex.quote(path)),
                             on_done=lambda: os.remove(path))

    def _move_spectator(self, cid, forward, right, up, yaw, pitch):
        """Free camera button of a card: release the spectator from the card's node, then move it directly."""
        if not self.connected:
            return
        snapshot = self.runner.snapshot()
        if cid == 'tracking':
            view = self.run_options['view']
            if view.currentText() != 'free':
                view.setCurrentText('free')
                self._warn_spectator_users(snapshot, cid)
        else:
            _, mode_key, _, _, release = DISPLAY_CAMERAS[cid]
            mode = self.run_options[mode_key]
            if mode.currentText() != release:
                mode.setCurrentText(release)
                if snapshot[cid]['state'] in (pr.STARTING, pr.RUNNING):
                    self._apply_camera(cid)
                else:
                    self._warn_spectator_users(snapshot, cid)
        step = self.run_options[cid + '_move_step'].value()
        turn = self.run_options[cid + '_turn_step'].value()
        self.worker.request('spectator_move', forward * step, right * step, up * step, yaw * turn, pitch * turn)

    def _select_card(self, cid):
        if cid != self.selected_card:
            self.selected_card = cid
            self.shown_log_version = -1
            for other, card in self.cards.items():
                card.set_selected(other == cid)
            self.run_log_title.setText(self.cards[cid].findChild(QLabel, 'cardTitle').text())
        self._refresh_run()

    def _clear_command_log(self):
        if self.selected_card:
            self.runner.clear_log(self.selected_card)
            self._refresh_run()

    def _stop_all_commands(self):
        owned = self.runner.owned_count()
        external = [cid for cid, st in self.runner.snapshot().items() if not st['owned'] and st['external_pids']]
        if external:
            reply = QMessageBox.question(
                self, '전체 종료', 'GUI 밖에서 실행된 명령 {}개도 종료할까요?'.format(len(external)),
                QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel, QMessageBox.No)
            if reply == QMessageBox.Cancel:
                return
            self.runner.stop_all(owned_only=reply != QMessageBox.Yes)
        elif owned:
            self.runner.stop_all(owned_only=True)

    def _refresh_run(self):
        snapshot = self.runner.snapshot()
        index = self.pose_spawn_index
        text = '스폰 포인트 {}에서 시작'.format(index) if index is not None else '스폰 포인트에서 시작 (선택 없음)'
        if self.run_options['from_spawn'].text() != text:
            self.run_options['from_spawn'].setText(text)
        for cid, card in self.cards.items():
            st = snapshot[cid]
            if st['owned']:
                detail = 'pid {}'.format(st['pid'])
            elif st['external_pids']:
                detail = '외부 pid ' + ', '.join(map(str, st['external_pids']))
            else:
                detail = ''
            if st['message']:
                detail = st['message'] if not detail else detail + ' · ' + st['message']
            if st['owned'] or st['state'] == pr.STOPPING:
                command = st['command']
            else:
                command, error = self._command(cid)
                command = command or error
            card.set_status(st['state'], detail, command)
        o = self.run_options
        if self.cards['bridge'].state not in ACTIVE_STATES:
            transform = o['transform'].currentText()
            o['publish'].setEnabled(transform == 'publish')
            o['truth_source'].setEnabled(transform == 'publish' and o['publish'].currentText() == 'evaluate')
            o['subscribe'].setEnabled(transform == 'subscribe')
            o['vehicle_id'].setEnabled(transform == 'subscribe' and o['subscribe'].currentText() == 'teleop')
        if 'ego_autopilot' in self.toggles:
            self.toggles['ego_autopilot'].setEnabled(
                self.connected and o['transform'].currentText() != 'subscribe')
        self._update_bridge_mode_visibility()
        self._update_guest_mode_visibility()
        if self.cards['guest'].state not in ACTIVE_STATES:
            guest_transform = o['guest_transform'].currentText()
            o['guest_publish'].setEnabled(guest_transform == 'publish')
            o['guest_truth_source'].setEnabled(
                guest_transform == 'publish' and o['guest_publish'].currentText() == 'evaluate')
            o['guest_subscribe'].setEnabled(guest_transform == 'subscribe')
            o['guest_vehicle_id'].setEnabled(
                guest_transform == 'subscribe' and o['guest_subscribe'].currentText() == 'teleop')
        for cid, button in self.camera_apply_buttons.items():
            button.setEnabled(snapshot[cid]['state'] in (pr.STARTING, pr.RUNNING))
        for cid, buttons in self.view_buttons.items():
            view = self._view_of(cid)
            usable = view in ('chase', 'top') and (
                cid == 'tracking' or o[DISPLAY_CAMERAS[cid][1]].currentText() == DISPLAY_CAMERAS[cid][3])
            for button, action in buttons:
                button.setEnabled(usable and (action != 'pitch' or view == 'chase'))
        for button in self.pad_buttons:
            button.setEnabled(self.connected)
        cid = self.selected_card
        if cid and snapshot[cid]['log_version'] != self.shown_log_version:
            self.shown_log_version = snapshot[cid]['log_version']
            bar = self.run_log.verticalScrollBar()
            at_bottom = bar.value() >= bar.maximum() - 4
            self.run_log.setPlainText(self.runner.log_text(cid))
            if at_bottom:
                bar.setValue(bar.maximum())

    # ------------------------------------------------------------------ time and weather

    def _update_sun_latlon(self):
        offset, proj = self._georeference()
        try:
            self.sun_latlon = tw.origin_latlon(offset, proj)
        except Exception as e:  # pylint: disable=broad-except
            self.sun_latlon = tw.origin_latlon(KIAPI_OFFSET)
            self.log('태양 위치: 맵 원점의 위도/경도를 구하지 못해 KIAPI 값을 씁니다 ({})'.format(e), 'warn')

    def _update_weather_buttons(self):
        self.btn_weather_read.setEnabled(self.connected)
        self.btn_weather_apply.setEnabled(self.connected)
        self.btn_preset.setEnabled(self.connected and bool(self.weather_presets))

    def _update_sun_hint(self):
        lat, lon = self.sun_latlon
        if self.sun_from_clock:
            mode = '{} KST로 계산'.format(self.sun_clock.strftime('%Y-%m-%d %H:%M'))
        else:
            mode = '직접 지정 (시각과 무관)'
        night = ' · 밤 (고도 < 0°)' if self.weather['sun_altitude_angle'] < 0.0 else ''
        self.sun_hint.setText('맵 원점 위도 {:.3f}°, 경도 {:.3f}° · 태양: {}{}'.format(lat, lon, mode, night))

    def _set_weather_controls(self):
        """Controls from self.weather; values out of a control's range stay in self.weather unchanged."""
        for key, control in self.weather_controls.items():
            control.set_value(self.weather[key])
        self._update_sun_hint()

    def _set_sun_clock(self, clock, follow=True):
        """Shows clock in the date and time controls; with follow the sun angles are computed from it."""
        self.sun_clock = clock
        self.date_edit.blockSignals(True)
        self.date_edit.setDate(QDate(clock.year, clock.month, clock.day))
        self.date_edit.blockSignals(False)
        self.time_slider.blockSignals(True)
        self.time_slider.setValue(clock.hour * 60 + clock.minute)
        self.time_slider.blockSignals(False)
        self.time_label.setText(clock.strftime('%H:%M:%S KST'))
        if follow:
            self.sun_from_clock = True
            altitude, azimuth = tw.carla_sun(*self.sun_latlon, clock, self.azimuth_offset.value())
            self.weather['sun_altitude_angle'] = round(altitude, 2)
            self.weather['sun_azimuth_angle'] = round(azimuth, 2)
            for key in ('sun_altitude_angle', 'sun_azimuth_angle'):
                self.weather_controls[key].set_value(self.weather[key])
        self._update_sun_hint()

    def _on_clock_edited(self, *_args):
        date = self.date_edit.date()
        minutes = self.time_slider.value()
        self._set_sun_clock(datetime.datetime(date.year(), date.month(), date.day(), minutes // 60, minutes % 60,
                                              tzinfo=tw.KST))
        self._weather_changed()

    def _clock_now(self):
        self._set_sun_clock(datetime.datetime.now(tw.KST).replace(microsecond=0))
        self._weather_changed()

    def _on_azimuth_offset(self, _value):
        if self.sun_from_clock:
            self._set_sun_clock(self.sun_clock)
            self._weather_changed()

    def _on_weather_edited(self, key, value):
        self.weather[key] = value
        if key in ('sun_altitude_angle', 'sun_azimuth_angle'):
            # A hand set sun would be overwritten by the next step of the time flow.
            self.toggles['time_flow'].setChecked(False)
            self.sun_from_clock = False
            self._update_sun_hint()
        self._weather_changed()

    def _weather_changed(self):
        if self.connected and self.toggles['weather_auto'].isChecked():
            self.weather_timer.start()

    def _apply_weather(self):
        self.weather_timer.stop()
        if not self.connected:
            self.weather_status.setText('서버에 연결되지 않아 적용하지 않았습니다')
            return
        self.worker.set_weather(self.weather)

    def _load_preset(self):
        name = self.preset_combo.currentText()
        preset = self.weather_presets.get(name)
        if preset is None:
            return
        self.toggles['time_flow'].setChecked(False)
        self.weather = tw.preset_values(self.weather, preset)
        self.sun_from_clock = False
        self._set_weather_controls()
        self.log('날씨 프리셋 {} 불러옴'.format(name))
        if self.toggles['weather_auto'].isChecked():
            self._apply_weather()
        else:
            self.weather_status.setText('프리셋 {}를 불러왔습니다. "적용"을 누르면 서버에 보냅니다'.format(name))

    def _toggle_time_flow(self):
        if self.toggles['time_flow'].isChecked():
            self.time_flow_last = time.monotonic()
            self._set_sun_clock(self.sun_clock)
            self._apply_weather()
            self.time_flow_timer.start(TIME_FLOW_PERIOD_MS)
        else:
            self.time_flow_timer.stop()

    def _advance_time(self):
        now = time.monotonic()
        elapsed, self.time_flow_last = now - self.time_flow_last, now
        speed = tw.TIME_SPEEDS[self.time_speed_combo.currentIndex()]
        self._set_sun_clock(self.sun_clock + datetime.timedelta(seconds=elapsed * speed))
        if self.connected:
            self.worker.set_weather(self.weather)

    def _weather_from_server(self, values, text):
        self.weather.update(values)
        if not self.toggles['time_flow'].isChecked():
            self.sun_from_clock = False
        self._set_weather_controls()
        self.weather_status.setText(text)

    def close_from_signal(self):
        self.force_close = True
        self.close()

    def closeEvent(self, event):
        owned = self.runner.owned_count()
        if owned and not self.force_close:
            reply = QMessageBox.question(
                self, '닫기', 'GUI가 실행한 명령 {}개를 종료하고 닫을까요?'.format(owned),
                QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Yes)
            if reply != QMessageBox.Yes:
                event.ignore()
                return
        self.timer.stop()
        self.run_timer.stop()
        self.weather_timer.stop()
        self.time_flow_timer.stop()
        self.worker.request('stop')
        if owned:
            print('GUI가 실행한 명령 {}개를 종료합니다'.format(owned), flush=True)
        QApplication.setOverrideCursor(Qt.WaitCursor)
        self.runner.shutdown()
        QApplication.restoreOverrideCursor()
        event.accept()

    # ------------------------------------------------------------------ worker events

    def _poll_events(self):
        try:
            while True:
                event = self.worker.events.get_nowait()
                getattr(self, '_evt_' + event[0])(*event[1:])
        except queue.Empty:
            pass
        self._poll_maps()

    def _evt_status(self, text):
        self.log(text)

    def _evt_ok(self, text):
        self.log(text, 'ok')

    def _evt_ego_autopilot(self, enabled, actor_id):
        text = "ego 차량 '{}' (id {}) autopilot {}".format(
            self.role_name(), actor_id, 'ON' if enabled else 'OFF')
        self.ego_autopilot_status.setText(text)
        self.log(text, 'ok')

    def _evt_error(self, text):
        self.log(text, 'error')
        if not self.connected:
            self._set_connection('error', '연결 실패')

    def _evt_disconnected(self):
        self.connected = False
        self.ego = None
        self.traffic_vehicles = []
        self.traffic_walkers = []
        if self.conn_state != 'error':
            self._set_connection('offline', '오프라인')
        self.ego_label.setText('연결되지 않음')
        self.ego_label.setStyleSheet('color: #8a8a9a;')
        self.lights_status.setText('연결 후 ego 차량의 VehicleLightState를 시험합니다')
        self._sync_light_checks(0)
        self.traffic_count_vehicles.setText('—')
        self.traffic_count_walkers.setText('—')
        self.traffic_list.clear()
        self.traffic_status.setText('서버에 연결하면 NPC 트래픽을 제어합니다')
        self._update_buttons()
        self._update_weather_buttons()
        self._update_traffic_buttons()
        self.canvas.update()

    def _evt_connected(self, info):
        self.connected = True
        self.map_name = info['map']
        if info['geo'] is not None:
            proj, offset = info['geo']
            if (tuple(offset), proj) != self.georef:
                self.georef = (tuple(offset), proj)
                self._reload_maps()
        else:
            self.log('맵 geoReference를 읽지 못해 --offset을 씁니다: {}'.format(info['geo_error']), 'warn')
        self.spawn_points = info['spawn_points']
        self._set_blueprints(info['blueprints'])
        self.traffic_npc_bps = {
            'vehicle': list(info['blueprints']),
            'walker': list(info.get('walker_blueprints', [])),
        }
        self._traffic_kind_changed()
        if hasattr(self, 'teleop_car_list'):
            self._fill_teleop_object_blueprint_widgets()
            self._load_teleop_display_ui()
        self._set_connection('connected', '{} · {} · {} · 스폰 포인트 {}개 · {}'.format(
            info['address'], info['version'], info['map'], len(self.spawn_points),
            '동기' if info['sync'] else '비동기'))
        self.log('연결됨: 맵 {}, 스폰 포인트 {}개'.format(info['map'], len(self.spawn_points)), 'ok')
        self._update_buttons()
        self.weather_presets = info['presets']
        self._update_sun_latlon()
        text = '연결할 때 서버 날씨를 불러왔습니다'
        if not info['weather_enabled']:
            text += ' · 경고: 이 서버 맵은 날씨가 꺼져 있어(is_weather_enabled false) 적용해도 보이지 않을 수 있습니다'
            self.log(text, 'warn')
        self._weather_from_server(info['weather'], text)
        self._update_weather_buttons()
        self.traffic_status.setText('Traffic Manager 포트 {} · role_name autopilot NPC와 보행자를 제어합니다'.format(
            info.get('tm_port', 8000)))
        self._update_traffic_buttons()
        self.canvas.update()

    def _evt_traffic(self, info):
        self.traffic_vehicles = info.get('vehicles', [])
        self.traffic_walkers = info.get('walkers', [])
        nv, nw = info.get('num_vehicles', 0), info.get('num_walkers', 0)
        self.traffic_count_vehicles.setText(str(nv))
        self.traffic_count_walkers.setText(str(nw))
        if not info.get('quiet'):
            self.traffic_target_vehicles.setValue(nv)
            self.traffic_target_walkers.setValue(nw)
        self._fill_traffic_list(self.traffic_vehicles, self.traffic_walkers)
        tick_note = '' if info.get('ticking', True) else ' · world tick 없음'
        if not info.get('quiet'):
            self.traffic_status.setText('차량 {} · 보행자 {}{}'.format(nv, nw, tick_note))
        self._update_traffic_buttons()

    def _set_blueprints(self, blueprints):
        current = self.blueprint_combo.currentText().strip()
        self.blueprint_combo.clear()
        self.blueprint_combo.addItems(blueprints)
        if current and current not in blueprints:
            self.blueprint_combo.insertItem(0, current)
        self.blueprint_combo.setCurrentText(current)

    def _evt_ego(self, ego, count, ticking):
        self.ego = ego
        if ego is None:
            self.ego_label.setText("role_name '{}' 차량 없음{}".format(
                self.role_name(), '' if ticking else ' · world tick 없음'))
            self.ego_label.setStyleSheet('color: #8a8a9a;')
            self.lights_status.setText('ego 차량 없음')
        else:
            self.extent = ego['extent']
            pose = ego['pose']
            self.ego_label.setText('{} (id {}){}\nX {:.2f}  Y {:.2f}  Z {:.2f}  yaw {:.1f}°{}'.format(
                ego['type_id'], ego['id'], ', {}대 중 최신'.format(count) if count > 1 else '',
                pose['x'], pose['y'], pose['z'], pose['yaw'], '' if ticking else '\nworld tick 없음'))
            self.ego_label.setStyleSheet('color: {};'.format('#2ecc71' if ticking else '#f1c40f'))
            # Poll updates the status label only; checkboxes stay as the user set them until 적용/읽기.
            if 'light_state' in ego:
                self._set_lights_status(ego['light_state'], ego['type_id'])
            self._follow_ego()
        self._update_buttons()
        self.canvas.update()

    def _evt_lights(self, mask, type_id):
        self._sync_light_checks(mask)
        self._set_lights_status(mask, type_id)

    def _evt_spectator(self, pose):
        text = 'spectator  X {:.1f}  Y {:.1f}  Z {:.1f}  yaw {:.1f}°  pitch {:.1f}°'.format(
            pose['x'], pose['y'], pose['z'], pose['yaw'], pose['pitch'])
        for label in self.spectator_labels:
            label.setText(text)

    def _evt_weather(self, values, source):
        if source == 'set':
            self.weather_status.setText('{} 서버에 적용했습니다{}'.format(
                time.strftime('%H:%M:%S'), '' if self.worker.ticking else ' (world tick 없음: tick 후 화면에 반영)'))
        else:
            self._weather_from_server(values, '{} 서버 날씨를 읽었습니다'.format(time.strftime('%H:%M:%S')))
            self.log('서버 날씨를 읽었습니다')

    def _evt_weather_error(self, text):
        self.weather_status.setText('날씨 적용 실패: {}'.format(text))

    def _evt_ground(self, pose_id, z, label):
        if pose_id != self.pose_id or self.pose is None:
            return
        if z is None:
            self._set_pose(self.pose, self.pose_source.replace(' (서버 노면 조회 중)', '') +
                           ', 서버에 노면 없음 ({})'.format(label), new_id=False)
            return
        pose = dict(self.pose)
        pose['z'] = z + self.args.z_clearance
        self._set_pose(pose, self.pose_source.replace('z: SHP (서버 노면 조회 중)', 'z: 서버 노면 ({})'.format(label)),
                       new_id=False)


def default_maps_dir():
    try:
        from ament_index_python.packages import get_package_share_directory  # pylint: disable=import-outside-toplevel
        path = os.path.join(get_package_share_directory('kiapi_carla_bridge'), MAPS_SUBDIR)
        if os.path.isdir(path):
            return path
    except (ImportError, LookupError):
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', '..', '..', MAPS_SUBDIR))


def find_map_dirs(root):
    """(label, directory) of every directory under root with HD map shapefiles, sorted by label."""
    found = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames.sort()
        if not any(f.lower().endswith('.shp') for f in filenames):
            continue
        parts = os.path.relpath(dirpath, root).split(os.sep)
        if len(parts) > 1 and parts[-1].startswith('HDMap_'):
            parts = parts[:-1]
        if parts[0].startswith(MAP_PREFIX):
            parts[0] = parts[0][len(MAP_PREFIX):]
        found.append((' / '.join(parts), dirpath))
    return sorted(found)


def package_config_root():
    """share/.../config of the installed package, or of the sources next to this file."""
    try:
        from ament_index_python.packages import get_package_share_directory  # pylint: disable=import-outside-toplevel
        path = os.path.join(get_package_share_directory('kiapi_carla_bridge'), 'config')
        if os.path.isdir(path):
            return path
    except (ImportError, LookupError):
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', '..', '..', 'config'))


def package_config_file(relative):
    """Absolute path of a file under package config/ (relative path as in launch display_config_file)."""
    return os.path.join(package_config_root(), relative)


def bridge_config_dir(version='010'):
    """config/<version> of the installed package, or of the sources next to this file."""
    path = os.path.join(package_config_root(), version)
    if os.path.isdir(path):
        return path
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', '..', '..', 'config', version))


def bridge_config_path(vehicle, param='default'):
    """config/010/<vehicle>/<param>.yaml of the installed package, or of the sources next to this file."""
    return os.path.join(bridge_config_dir('010'), vehicle, '{}.yaml'.format(param))


def list_bridge_vehicles(version='010'):
    """Vehicle folder names under config/<version>/ that contain launchable yaml params."""
    fallback = ['ioniq5', 'ioniq5_light', 'ioniq5_lidar', 'mkz', 'mustang']
    directory = bridge_config_dir(version)
    names = []
    try:
        entries = os.listdir(directory)
    except OSError:
        return list(fallback)
    for name in entries:
        path = os.path.join(directory, name)
        if not os.path.isdir(path) or ' ' in name:
            continue
        if list_bridge_params(name, version):
            names.append(name)
    return sorted(names) or list(fallback)


def package_scripts_dir():
    """Package scripts/ next to config (source tree), for docker_run_compose.sh etc."""
    config_root = package_config_root()
    return os.path.normpath(os.path.join(config_root, '..', 'scripts'))


def list_bridge_params(vehicle, version='010'):
    """Param stems under config/<version>/<vehicle>/*.yaml; skips calibration, stream receive configs."""
    directory = os.path.join(bridge_config_dir(version), vehicle)
    names = []
    try:
        filenames = os.listdir(directory)
    except OSError:
        return ['default'] if vehicle else []
    for fname in filenames:
        if not fname.endswith('.yaml'):
            continue
        stem = fname[:-5]
        if ' ' in stem or 'calibration' in stem:
            continue
        # Stream configs are for carla_rtsp_stream_010, not the bridge launch.
        if stem in ('wireless_rtsp_stream', 'wireless_rtsp') or stem.endswith('_stream'):
            continue
        names.append(stem)
    return sorted(names)


def list_stream_params(vehicle, version='010'):
    """Receive/stream param stems (*_stream) under config/<version>/<vehicle>/."""
    directory = os.path.join(bridge_config_dir(version), vehicle)
    names = []
    try:
        filenames = os.listdir(directory)
    except OSError:
        return ['wireless_rtsp_stream']
    for fname in filenames:
        if not fname.endswith('.yaml'):
            continue
        stem = fname[:-5]
        if ' ' in stem:
            continue
        if stem == 'wireless_rtsp_stream' or stem.endswith('_stream'):
            names.append(stem)
    return sorted(names) or ['wireless_rtsp_stream']


def list_bridge_config_names(version='010'):
    """Legacy helper: vehicle-param stems for callers that still expect a flat list."""
    names = []
    for vehicle in list_bridge_vehicles(version):
        for param in list_bridge_params(vehicle, version):
            names.append('{}-{}'.format(vehicle, param))
    return names or ['ioniq5-default']


def _num(value):
    """Float for a launch argument or a parameter file: always with a decimal point (8.0, -15.0, 2.5)."""
    text = '{:.3f}'.format(float(value)).rstrip('0')
    return text + '0' if text.endswith('.') else text


def load_bridge_config(path):
    """ros__parameters of a bridge config file (config/<version>/<name>.yaml)."""
    import yaml  # pylint: disable=import-outside-toplevel
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    for value in data.values():
        if isinstance(value, dict) and 'ros__parameters' in value:
            return value['ros__parameters'] or {}
    return {}


def package_version():
    """kiapi_carla_bridge version from package.xml (installed share or source tree)."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory  # pylint: disable=import-outside-toplevel
        candidates.append(os.path.join(get_package_share_directory('kiapi_carla_bridge'), 'package.xml'))
    except Exception:  # pylint: disable=broad-except
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    candidates.append(os.path.normpath(os.path.join(here, '..', '..', '..', 'package.xml')))
    for path in candidates:
        if not os.path.isfile(path):
            continue
        try:
            import xml.etree.ElementTree as ET  # pylint: disable=import-outside-toplevel
            text = ET.parse(path).getroot().findtext('version')
            if text:
                return text.strip()
        except Exception:  # pylint: disable=broad-except
            continue
    return '?'


def _optional(cast):
    """argparse type where an empty value (--host= from a launch file) means "not given"."""
    return lambda text: cast(text) if text.strip() else None


def main():
    parser = argparse.ArgumentParser(description='Pick or place the ego vehicle pose on an HD map '
                                                 '(CARLA 0.10.0, no ROS).')
    parser.add_argument('--config', default=None,
                        help='bridge config yaml: host, port, timeout, role_name and vehicle_filter are read '
                             'from it; the options below override it')
    parser.add_argument('--host', type=_optional(str), help='CARLA server IP (default 192.168.13.7)')
    parser.add_argument('--port', type=_optional(int), help='CARLA RPC port (default 2000)')
    parser.add_argument('--timeout', type=_optional(float), help='CARLA client timeout [s] (default 10)')
    parser.add_argument('--role-name', type=_optional(str), help='role_name of the ego vehicle (default ego_vehicle)')
    parser.add_argument('--filter', type=_optional(str), help='blueprint for "Spawn" (default vehicle.kiapi.ioniq5)')
    parser.add_argument('--tm-port', type=_optional(int), dest='tm_port',
                        help='Traffic Manager port (default 8000, or config tm_port)')
    parser.add_argument('--maps-dir', default=None,
                        help='HD map root; every directory below it with *.shp files is listed '
                             '(default: share/kiapi_carla_bridge/{})'.format(MAPS_SUBDIR))
    parser.add_argument('--map', default=DEFAULT_MAP,
                        help='HD map shown at start: part of its name in the list (default: {})'.format(DEFAULT_MAP))
    parser.add_argument('--shp-dir', default=None,
                        help='extra directory with *.shp files, shown at start instead of --map')
    parser.add_argument('--offset', type=float, nargs=3, default=KIAPI_OFFSET, metavar=('X', 'Y', 'Z'),
                        help='OpenDRIVE header offset used until the server provides it (default: KIAPI)')
    parser.add_argument('--z-clearance', type=float, default=0.5, help='height above the road for manual poses [m]')
    parser.add_argument('--offline', action='store_true', help='do not connect at start')
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args, _ = parser.parse_known_args(argv)

    config = {}
    if args.config:
        try:
            config = load_bridge_config(args.config)
        except (OSError, ValueError) as e:
            print('cannot read --config {}: {}'.format(args.config, e))
            return 1
    for name, key, default in (('host', 'host', '192.168.13.7'), ('port', 'port', 2000),
                               ('timeout', 'timeout', 10.0), ('role_name', 'role_name', 'ego_vehicle'),
                               ('filter', 'vehicle_filter', 'vehicle.kiapi.ioniq5'),
                               ('tm_port', 'tm_port', 8000)):
        if getattr(args, name) is None:
            value = config.get(key)
            setattr(args, name, type(default)(value) if value not in (None, '') else default)

    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        print('no display: set DISPLAY to run the GUI')
        return 1
    maps_dir = args.maps_dir or default_maps_dir()
    maps = find_map_dirs(maps_dir)
    if args.shp_dir:
        shp_dir = os.path.abspath(args.shp_dir)
        maps.insert(0, (os.path.basename(shp_dir), shp_dir))
        map_index = 0
    else:
        map_index = next((i for i, (label, _) in enumerate(maps) if args.map.lower() in label.lower()), 0)
    if not maps:
        print('no HD map shapefiles under {} (use --maps-dir or --shp-dir)'.format(maps_dir))
        return 1
    try:
        shp_map = ShpMap(maps[map_index][1], args.offset)
    except (OSError, ValueError) as e:
        print('cannot load the shapefiles: {} (use --map, --maps-dir or --shp-dir)'.format(e))
        return 1
    app = QApplication(sys.argv[:1])
    app.setStyleSheet(APP_QSS)
    win = SpawnPoseWindow(shp_map, args, maps, map_index)
    win.show()
    if not args.offline:
        win.connect()
    # Ctrl+C in the terminal (or SIGINT/SIGTERM from ros2 launch) stops the commands started here and
    # closes the window. Python only runs signal handlers between Qt events, hence the idle timer.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, win.close_from_signal))
    idle = QTimer()
    idle.timeout.connect(lambda: None)
    idle.start(200)
    return app.exec_()


if __name__ == '__main__':
    raise SystemExit(main())
