"""Lightweight solid-model preview using the project kinematics and decimated STL meshes."""
import io
import math
from pathlib import Path
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from gravity_numpy import UrdfModel

MODELS = Path(__file__).resolve().parents[1] / "models"
PREVIEW_MESHES = MODELS / "meshes" / "preview"
POSE_DEFAULTS = {f"{side}_finger_{i}_slide": .01 for side in ("left", "right") for i in (1, 2)}
ARM_COLORS = {"left": "#2f73c9", "right": "#148371"}
BASE_COLOR = "#68788c"
GRIPPER_COLOR = {"left": "#4d8bd8", "right": "#2e9a84"}
MAX_YAW = math.pi
MIN_PITCH, MAX_PITCH = math.radians(-85), math.radians(85)
VIEW_CENTER = np.array([-.20, 0., .32])
LIGHT = np.array([-0.35, 0.55, 0.76])
LIGHT = LIGHT / np.linalg.norm(LIGHT)
STL_DTYPE = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attr", "<u2")])


def robot_xml():
    source = MODELS / "urdf" / "tbd6.urdf.xacro"
    if shutil.which("xacro"):
        return subprocess.check_output(["xacro", str(source), f"mesh_prefix:={MODELS / 'meshes'}"],
                                       timeout=8, text=True)
    root = ET.parse(source.parent / "origin" / "tbd6.urdf").getroot()
    for mesh in root.iter("mesh"):
        original = Path(mesh.get("filename"))
        mesh.set("filename", str(MODELS / "meshes" / original.parent.name / original.name))
    return ET.tostring(root, encoding="unicode")


def load_stl(path, scale=.001):
    data = Path(path).read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    faces = np.frombuffer(data, dtype=STL_DTYPE, count=count, offset=84)["vertices"]
    return faces.astype(np.float64) * scale


def shade(color, factor):
    red, green, blue = color.redF(), color.greenF(), color.blueF()
    return G.QColor.fromRgbF(*[min(1., max(0., value * factor)) for value in (red, green, blue)])


class ModelPreview(W.QWidget):
    def __init__(self, geometry=None):
        super().__init__()
        self.setMinimumSize(400, 185)
        self.setToolTip("左键拖动：360° 旋转 · 滚轮缩放")
        self.yaw, self.pitch = math.radians(12), math.radians(27)
        self.scale = 1.0
        self.last = None
        if geometry is None:
            self._load_geometry()
        else:
            # Read-only mesh data and FK tree. Each view owns its pose and camera.
            self.model = geometry.model
            self.meshes = geometry.meshes
            self.colors = geometry.colors
        self.q = None
        self.poses = {}
        self.set_pose({})

    def _load_geometry(self):
        self.model = UrdfModel(io.StringIO(robot_xml()))
        self.chains = {
            side: [self.model.joints[f"{side}_j{i}"]["child"] for i in range(1, 7)]
            + [f"{side}_gripper_base"] for side in ARM_COLORS
        }
        self.gripper_links = [f"{side}_{part}" for side in ARM_COLORS
                              for part in ("gripper_base", "finger_1", "finger_2")]
        self.meshes = {}
        self.colors = {}
        for name in ["base_link"] + [link for chain in self.chains.values() for link in chain] + self.gripper_links:
            path = PREVIEW_MESHES / f"{name}.stl"
            if not path.exists():
                path = MODELS / "meshes" / "visual" / f"{name}.stl"
            self.meshes[name] = load_stl(path)
            if name == "base_link":
                self.colors[name] = G.QColor(BASE_COLOR)
            elif name.endswith(("gripper_base", "finger_1", "finger_2")):
                side = name.split("_", 1)[0]
                self.colors[name] = G.QColor(GRIPPER_COLOR.get(side, BASE_COLOR))
            else:
                side = name.split("_", 1)[0]
                self.colors[name] = G.QColor(ARM_COLORS.get(side, BASE_COLOR))

    def set_pose(self, q):
        pose = {**POSE_DEFAULTS, **q}
        if pose == self.q:
            return
        self.q = pose
        self.poses = self.model.fk(pose)
        self.update()

    def mousePressEvent(self, event):
        if event.button() == C.Qt.LeftButton:
            self.last = event.pos()

    def mouseReleaseEvent(self, event):
        if event.button() == C.Qt.LeftButton:
            self.last = None

    def mouseMoveEvent(self, event):
        if self.last is not None:
            delta = event.pos() - self.last
            self.last = event.pos()
            self.rotate(delta.x(), delta.y())

    def rotate(self, dx, dy):
        # Full azimuth orbit, plus a wide elevation range; keep zero roll.
        self.yaw = (self.yaw - .008 * dx + MAX_YAW) % (2 * MAX_YAW) - MAX_YAW
        self.pitch = max(MIN_PITCH, min(MAX_PITCH, self.pitch - .008 * dy))
        self.update()

    def wheelEvent(self, event):
        step = event.angleDelta().y() / 120
        self.scale = min(2.4, max(.55, self.scale * 1.12**step))
        self.update()

    def view_basis(self):
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        cos_pitch, sin_pitch = math.cos(self.pitch), math.sin(self.pitch)
        right = np.array([-sin_yaw, cos_yaw, 0])
        # Zero roll: screen-up always has a positive world-Z component.
        up = np.array([-cos_yaw*sin_pitch, -sin_yaw*sin_pitch, cos_pitch])
        forward = np.array([cos_yaw*cos_pitch, sin_yaw*cos_pitch, sin_pitch])
        return np.column_stack((right, -up)), forward

    def _mesh_polygons(self, screen, depth, pixels, offset):
        polygons = []
        for name, triangles in self.meshes.items():
            rotation, translation = self.poses[name]
            world = triangles @ rotation.T + translation
            normals = np.cross(world[:, 1] - world[:, 0], world[:, 2] - world[:, 0])
            lengths = np.linalg.norm(normals, axis=1)
            valid = lengths > 1e-12
            if not valid.any():
                continue
            normals[valid] /= lengths[valid, None]
            facing = normals @ depth
            visible = valid & (facing > 1e-9)
            if not visible.any():
                continue
            face_world = world[visible]
            projected = face_world @ screen * pixels + offset
            face_depth = face_world.mean(axis=1) @ depth
            normal = normals[visible]
            illumination = .34 + .66 * np.clip(normal @ LIGHT, 0., 1.)
            base = self.colors[name]
            colors = [shade(base, float(value)) for value in illumination]
            for index in range(len(projected)):
                polygons.append((float(face_depth[index]), projected[index], colors[index]))
        polygons.sort(key=lambda item: item[0])
        return polygons

    def paintEvent(self, event):
        painter = G.QPainter(self)
        painter.setRenderHint(G.QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), G.QColor("#eaf0f8"))
        screen, depth = self.view_basis()
        pixels = min(self.width()/1.05, self.height()/.83) * self.scale
        offset = np.array([self.width()/2, self.height()*.50]) - VIEW_CENTER @ screen * pixels

        def project(point):
            return C.QPointF(*(point @ screen * pixels + offset))

        painter.setPen(G.QColor("#d8e3f2"))
        for tick in np.linspace(-1, 1, 11):
            painter.drawLine(project(np.array([tick, -1, 0])), project(np.array([tick, 1, 0])))
            painter.drawLine(project(np.array([-1, tick, 0])), project(np.array([1, tick, 0])))

        polygons = self._mesh_polygons(screen, depth, pixels, offset)
        painter.setPen(C.Qt.NoPen)
        for _, triangle, color in polygons:
            polygon = G.QPolygonF([C.QPointF(point[0], point[1]) for point in triangle])
            painter.setBrush(color)
            painter.drawPolygon(polygon)

        painter.setFont(self.font())
        legend_x = 14
        for side, label in (("left", "左臂"), ("right", "右臂")):
            painter.setPen(C.Qt.NoPen)
            painter.setBrush(G.QColor(ARM_COLORS[side]))
            painter.drawEllipse(C.QPointF(legend_x+4, 19), 4, 4)
            painter.setPen(G.QColor("#435770"))
            painter.drawText(C.QPointF(legend_x+14, 19 + painter.fontMetrics().ascent()/3), label)
            legend_x += painter.fontMetrics().horizontalAdvance(label)+30
