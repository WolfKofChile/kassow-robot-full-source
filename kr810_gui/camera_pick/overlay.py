"""Image positions of the markers both apps draw (pure geometry, no drawing).

With the robot at the capture Z and tool orientation (the camera moves with
the gripper, so this also holds at the verify poses):
  camera_centre  middle of the image
  gripper_axis   where an object straight under the flange appears: ref - A (C - N)
  reference      where a disc must appear for the fixed move capture -> pick to land on it
  x_dir / y_dir  image direction (px per mm) of a disc lying further along robot +X / +Y
  x_axis / y_axis  the robot X / Y axis through the camera centre, clipped to the image:
                 [negative end, positive end] in pixels (the thin full-screen lines)
  axes_tilt_deg  how far robot X / Y lean from the image rows / columns (degrees, unsigned)
  gripper_from_camera_mm  gripper axis minus the camera-centre point, robot BASE mm at the disc height
  disc_from_camera_mm     disc minus the camera-centre point, robot BASE mm (also right at verify poses)
  disc_on_x / disc_on_y   where the disc projects onto the X / Y axis line (along robot Y / X)
"""

import math

import numpy as np

from .calibration import solve


def axis_segment(centre, direction, image_size):
    """The line through ``centre`` along ``direction``, clipped to the image: 2x2 [negative end, positive end]."""
    c = np.asarray(centre, float)
    u = np.asarray(direction, float)
    u = u / (np.linalg.norm(u) or 1.0)
    lo, hi = -math.inf, math.inf
    for k, size in ((0, float(image_size[0])), (1, float(image_size[1]))):
        if abs(u[k]) < 1e-12:
            continue
        a, b = (0.0 - c[k]) / u[k], (size - c[k]) / u[k]
        lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo > hi:
        return np.array([c, c])
    return np.array([c + lo * u, c + hi * u])


def axes_tilt_deg(x_dir, y_dir):
    """How far robot X / Y lean from the nearest image row / column direction, degrees in [0, 45]."""
    def lean(v, k):  # k = 0: from horizontal, 1: from vertical
        a = math.degrees(math.atan2(abs(v[1 - k]), abs(v[k])))
        return min(a, 90.0 - a)
    return lean(np.asarray(x_dir, float), 0), lean(np.asarray(y_dir, float), 1)


def overlay_points(cal, disc_pixel=None, image_size=(1280, 720), robot_xy=None):
    """``robot_xy``: where the robot was for the photo (None = capture pose); only the pick point uses it."""
    A = np.asarray(cal.px_per_mm, float)
    fixed = cal.pick_tcp[:2] - cal.capture_tcp[:2]
    M = np.asarray(cal.mm_per_px, float)
    centre = np.array([image_size[0] / 2.0, image_size[1] / 2.0])
    x_dir, y_dir = -A[:, 0], -A[:, 1]
    out = {
        "camera_centre": centre,
        "gripper_from_camera_mm": -(fixed + M @ (np.asarray(cal.reference_pixel, float) - centre)),
        "disc_from_camera_mm": None,
        "gripper_axis": cal.reference_pixel + A @ fixed,
        "reference": np.asarray(cal.reference_pixel, float),
        "x_dir": x_dir,
        "y_dir": y_dir,
        "x_axis": axis_segment(centre, x_dir, image_size),
        "y_axis": axis_segment(centre, y_dir, image_size),
        "axes_tilt_deg": np.array(axes_tilt_deg(x_dir, y_dir)),
        "fixed_move_mm": fixed,
        "disc": None, "offset_mm": None, "pick_tcp": None, "disc_on_x": None, "disc_on_y": None,
        "verified": bool(getattr(cal, "verified", True)),
    }
    if disc_pixel is not None:
        s = solve(cal, disc_pixel, robot_xy)
        rel = M @ (centre - np.asarray(disc_pixel, float))
        out.update(disc=np.asarray(disc_pixel, float), offset_mm=s.offset_mm, pick_tcp=s.pick_tcp,
                   disc_from_camera_mm=rel, disc_on_x=centre + rel[0] * x_dir, disc_on_y=centre + rel[1] * y_dir)
    return out
