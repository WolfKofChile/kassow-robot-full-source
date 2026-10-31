"""Pure robot-description loading and transform helpers."""

import math
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


def identity():
    return [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def matmul(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4)]
            for r in range(4)]


def xyz_rpy_matrix(xyz, rpy):
    x, y, z = xyz
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rot = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    out = identity()
    for row in range(3):
        for column in range(3):
            out[row][column] = rot[row][column]
    out[0][3], out[1][3], out[2][3] = x, y, z
    return out


def axis_angle_matrix(axis, angle):
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    if norm <= 1e-12:
        return identity()
    x, y, z = x / norm, y / norm, z / norm
    c, s, one = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    out = identity()
    out[0][0], out[0][1], out[0][2] = c + x*x*one, x*y*one - z*s, x*z*one + y*s
    out[1][0], out[1][1], out[1][2] = y*x*one + z*s, c + y*y*one, y*z*one - x*s
    out[2][0], out[2][1], out[2][2] = z*x*one - y*s, z*y*one + x*s, c + z*z*one
    return out


def translation_matrix(vector):
    out = identity()
    out[0][3], out[1][3], out[2][3] = vector
    return out


def scale_matrix(scale):
    out = identity()
    out[0][0], out[1][1], out[2][2] = scale
    return out


def vec3(text, default):
    if not text:
        return list(default)
    values = [float(value) for value in text.replace(",", " ").split()]
    return values if len(values) == 3 else list(default)


class RobotDescriptionLoader:
    """Load Xacro/URDF text without any Qt or VTK dependency."""

    @staticmethod
    def expand(path):
        path = Path(path).expanduser().resolve()
        if path.suffix.lower() != ".xacro" and not path.name.lower().endswith(".xacro"):
            return path.read_text(encoding="utf-8")
        try:
            import xacro
            return xacro.process_file(str(path)).toxml()
        except Exception as python_error:
            executable = shutil.which("xacro")
            if not executable:
                raise RuntimeError(
                    f"Xacro expansion failed ({python_error}) and the 'xacro' executable is unavailable"
                )
            result = subprocess.run(
                [executable, str(path)], check=False, text=True,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=15,
            )
            if result.returncode != 0:
                raise RuntimeError(result.stderr.strip() or "xacro expansion failed")
            return result.stdout

    @classmethod
    def parse(cls, path):
        robot = ET.fromstring(cls.expand(path))
        if robot.tag.split("}")[-1] != "robot":
            raise ValueError("expanded description root is not <robot>")
        return robot

    @staticmethod
    def parse_origin(element):
        if element is None:
            return identity()
        return xyz_rpy_matrix(
            vec3(element.attrib.get("xyz"), [0.0, 0.0, 0.0]),
            vec3(element.attrib.get("rpy"), [0.0, 0.0, 0.0]),
        )

    @staticmethod
    def global_materials(robot):
        colors = {}
        for material in robot.findall("material"):
            name, color = material.attrib.get("name", ""), material.find("color")
            if name and color is not None:
                rgba = [float(value) for value in color.attrib.get("rgba", "0.7 0.7 0.7 1").split()]
                if len(rgba) >= 3:
                    colors[name] = tuple(rgba[:3])
        return colors
