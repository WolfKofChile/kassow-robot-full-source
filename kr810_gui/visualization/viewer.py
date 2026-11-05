import math
from collections import defaultdict
from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import QLabel, QVBoxLayout, QWidget

from ..config import MODEL_RENDER_EPSILON_DEG, MODEL_RENDER_HZ
from .assets import VisualizationAssets
from .model import (
    RobotDescriptionLoader,
    axis_angle_matrix as _axis_angle_matrix,
    identity as _identity,
    matmul as _matmul,
    scale_matrix as _scale_matrix,
    translation_matrix as _translation_matrix,
    vec3 as _vec3,
)

# Presentation only. Raised Graphite (#1d222b) lets the dark KR810 links read
# against the background; presets frame the robot instead of leaving it small.
VIEW_BACKGROUND_RGB = (0.114, 0.133, 0.169)
VIEW_DISTANCE_FACTOR = 1.15


class RobotModelWidget(QWidget):
    """VTK KR810 viewer with URDF/Xacro kinematics.

    The widget can still display a single STL/OBJ/PLY/VTK mesh, but its main
    path is now a robot description.  It expands Xacro, resolves package://
    meshes, builds one VTK actor per visual link, and drives the first seven
    non-fixed joints from the KR810 sensed joint values (degrees).
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.assets = VisualizationAssets()
        self.description_loader = RobotDescriptionLoader()
        self._vtk_ok = False
        self._vtk_initializing = False
        self._joint_positions = [0.0] * 7
        self._pending_joint_positions = [0.0] * 7
        self._last_rendered_joint_positions = None
        self._live_enabled = True
        self._static_actor = None
        self._link_visuals = defaultdict(list)
        self._joints = []
        self._children_by_parent = defaultdict(list)
        self._root_link = None
        self._actuated_joint_index = {}
        self._robot_description_path = None
        self._missing_meshes = []

        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self.message = QLabel("Đang chuẩn bị khung nhìn 3D…")
        self.message.setObjectName("ViewerMessage")  # styled by the application style sheet
        self.message.setAlignment(Qt.AlignCenter)
        self.message.setWordWrap(True)
        self._layout.addWidget(self.message)

        # Lazy initialization: let Qt finish creating/showing its native window
        # before VTK asks for the OpenGL context.
        QTimer.singleShot(50, self._init_vtk)

        # VTK rendering is intentionally decoupled from the ROS state callback.
        # set_joint_positions() only stores the latest sample; this timer renders
        # at a bounded rate so a fast /kr/system/state stream cannot freeze Qt.
        self._render_timer = QTimer(self)
        self._render_timer.setInterval(max(50, int(1000.0 / max(1.0, MODEL_RENDER_HZ))))
        self._render_timer.timeout.connect(self._render_tick)
        self._render_timer.start()

    def _init_vtk(self):
        if self._vtk_ok or self._vtk_initializing:
            return
        self._vtk_initializing = True
        try:
            import vtk
            from vtkmodules.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor
            from vtkmodules.vtkRenderingAnnotation import vtkAxesActor
            from vtkmodules.vtkRenderingCore import vtkActor, vtkPolyDataMapper, vtkRenderer
            from vtkmodules.vtkInteractionWidgets import vtkOrientationMarkerWidget

            self.vtk = vtk
            self._vtk_actor_cls = vtkActor
            self._vtk_mapper_cls = vtkPolyDataMapper
            self.vtk_widget = QVTKRenderWindowInteractor(self)
            self.renderer = vtkRenderer()
            self.renderer.SetBackground(*VIEW_BACKGROUND_RGB)
            self.vtk_widget.GetRenderWindow().AddRenderer(self.renderer)
            self.interactor = self.vtk_widget.GetRenderWindow().GetInteractor()

            axes = vtkAxesActor()
            self.orientation = vtkOrientationMarkerWidget()
            self.orientation.SetOrientationMarker(axes)
            self.orientation.SetInteractor(self.interactor)
            self.orientation.SetViewport(0.0, 0.0, 0.16, 0.16)
            self.orientation.SetEnabled(1)
            self.orientation.InteractiveOff()

            self._layout.removeWidget(self.message)
            self.message.hide()
            self._layout.addWidget(self.vtk_widget)
            self.interactor.Initialize()
            self._vtk_ok = True
        except Exception as exc:
            self.message.setText(
                "Không hiển thị được mô hình 3D.\n"
                "Điều khiển robot vẫn hoạt động bình thường."
            )
            self.message.setToolTip(f"{type(exc).__name__}: {exc}")
        finally:
            self._vtk_initializing = False

    @property
    def vtk_available(self):
        return self._vtk_ok

    def _require_vtk(self):
        if not self._vtk_ok:
            self._init_vtk()
        if not self._vtk_ok:
            raise RuntimeError("VTK/OpenGL viewer is not available")

    # ------------------------------------------------------------------
    # Workspace discovery
    # ------------------------------------------------------------------
    @staticmethod
    def known_description_candidates():
        return VisualizationAssets().known_description_candidates()

    def auto_discover_and_load(self):
        errors = []
        candidates = self.known_description_candidates()
        if not candidates:
            raise FileNotFoundError(
                "No KR810 URDF/Xacro found under ~/kassow_ws/src or ~/dew_ws/src"
            )

        for path in candidates:
            try:
                info = self.load_robot_description(path)
                info["searched"] = len(candidates)
                return info
            except Exception as exc:
                errors.append(f"{path}: {type(exc).__name__}: {exc}")

        tail = "\n".join(errors[:5])
        raise RuntimeError(
            "KR810 descriptions were found, but none expanded into a usable robot model.\n"
            + tail
        )

    # ------------------------------------------------------------------
    # Portable model bundle
    # ------------------------------------------------------------------
    @staticmethod
    def bundled_model_path():
        return VisualizationAssets().bundled_model_path()

    @staticmethod
    def has_bundled_model():
        return VisualizationAssets().has_bundled_model()

    @classmethod
    def workspace_description_candidate(cls):
        return VisualizationAssets().workspace_description_candidate()

    def bundle_workspace_model(self, source_path=None):
        return self.assets.prepare_bundle(source_path)

    # ------------------------------------------------------------------
    # Xacro / URDF
    # ------------------------------------------------------------------
    @staticmethod
    def _expand_description(path):
        return RobotDescriptionLoader.expand(path)

    @staticmethod
    def _parse_origin(element):
        return RobotDescriptionLoader.parse_origin(element)

    @staticmethod
    def _global_materials(robot):
        return RobotDescriptionLoader.global_materials(robot)

    def _resolve_package_uri(self, uri, description_path):
        return self.assets.resolve_uri(uri, description_path)

    def _reader_for_mesh(self, mesh_path):
        ext = mesh_path.suffix.lower()
        vtk = self.vtk
        if ext == ".stl":
            return vtk.vtkSTLReader()
        if ext == ".obj":
            return vtk.vtkOBJReader()
        if ext == ".ply":
            return vtk.vtkPLYReader()
        if ext == ".vtk":
            return vtk.vtkPolyDataReader()
        return None

    def _actor_for_geometry(self, geometry, description_path, color):
        vtk = self.vtk
        mesh = geometry.find("mesh")
        source = None
        scale = [1.0, 1.0, 1.0]
        missing = None

        if mesh is not None:
            filename = mesh.attrib.get("filename", "")
            mesh_path = self._resolve_package_uri(filename, description_path)
            if mesh_path is None or not mesh_path.exists():
                missing = filename
                return None, scale, missing
            reader = self._reader_for_mesh(mesh_path)
            if reader is None:
                missing = f"unsupported mesh: {mesh_path}"
                return None, scale, missing
            reader.SetFileName(str(mesh_path))
            reader.Update()
            source = reader
            scale = _vec3(mesh.attrib.get("scale"), [1.0, 1.0, 1.0])
        else:
            box = geometry.find("box")
            cylinder = geometry.find("cylinder")
            sphere = geometry.find("sphere")
            if box is not None:
                size = _vec3(box.attrib.get("size"), [0.1, 0.1, 0.1])
                src = vtk.vtkCubeSource()
                src.SetXLength(size[0])
                src.SetYLength(size[1])
                src.SetZLength(size[2])
                src.Update()
                source = src
            elif cylinder is not None:
                src = vtk.vtkCylinderSource()
                src.SetRadius(float(cylinder.attrib.get("radius", "0.05")))
                src.SetHeight(float(cylinder.attrib.get("length", "0.1")))
                src.SetResolution(40)
                src.Update()

                # Important convention fix:
                #   URDF <cylinder> axis = local +Z
                #   vtkCylinderSource axis = local +Y
                # Without this +90 deg X rotation, the orange KR810 joint
                # cylinders appear perpendicular to their real rotation axis.
                tfm = vtk.vtkTransform()
                tfm.RotateX(90.0)
                filt = vtk.vtkTransformPolyDataFilter()
                filt.SetTransform(tfm)
                filt.SetInputConnection(src.GetOutputPort())
                filt.Update()
                source = filt
            elif sphere is not None:
                src = vtk.vtkSphereSource()
                src.SetRadius(float(sphere.attrib.get("radius", "0.05")))
                src.SetThetaResolution(40)
                src.SetPhiResolution(40)
                src.Update()
                source = src

        if source is None:
            return None, scale, missing

        mapper = self._vtk_mapper_cls()
        mapper.SetInputConnection(source.GetOutputPort())
        actor = self._vtk_actor_cls()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*color)
        return actor, scale, None

    def _clear_scene(self):
        if not self._vtk_ok:
            return
        self.renderer.RemoveAllViewProps()
        self._static_actor = None
        self._link_visuals.clear()
        self._joints = []
        self._children_by_parent.clear()
        self._root_link = None
        self._actuated_joint_index = {}
        self._missing_meshes = []

    def load_robot_description(self, file_path):
        self._require_vtk()
        path = Path(file_path).expanduser().resolve()
        if not path.exists():
            raise FileNotFoundError(str(path))

        robot = self.description_loader.parse(path)

        links = robot.findall("link")
        joints_xml = robot.findall("joint")
        if len(links) < 5 or len(joints_xml) < 7:
            raise ValueError(
                f"expanded description is not a complete KR810 robot ({len(links)} links, {len(joints_xml)} joints)"
            )

        self._clear_scene()
        global_materials = self._global_materials(robot)
        link_names = {link.attrib.get("name", "") for link in links}

        loaded_visuals = 0
        for link in links:
            link_name = link.attrib.get("name", "")
            for visual in link.findall("visual"):
                geometry = visual.find("geometry")
                if geometry is None:
                    continue
                color = (0.72, 0.74, 0.78)
                mat = visual.find("material")
                if mat is not None:
                    inline = mat.find("color")
                    if inline is not None:
                        rgba = [float(x) for x in inline.attrib.get("rgba", "0.72 0.74 0.78 1").split()]
                        if len(rgba) >= 3:
                            color = tuple(rgba[:3])
                    else:
                        color = global_materials.get(mat.attrib.get("name", ""), color)

                actor, scale, missing = self._actor_for_geometry(geometry, path, color)
                if missing:
                    self._missing_meshes.append(missing)
                if actor is None:
                    continue
                visual_origin = self._parse_origin(visual.find("origin"))
                self.renderer.AddActor(actor)
                vtk_matrix = self.vtk.vtkMatrix4x4()
                actor.SetUserMatrix(vtk_matrix)
                self._link_visuals[link_name].append(
                    {
                        "actor": actor,
                        "origin": visual_origin,
                        "scale": scale,
                        "vtk_matrix": vtk_matrix,
                    }
                )
                loaded_visuals += 1

        if loaded_visuals == 0:
            raise ValueError("description contains no loadable visual mesh/geometry")

        child_links = set()
        for joint_el in joints_xml:
            parent_el = joint_el.find("parent")
            child_el = joint_el.find("child")
            if parent_el is None or child_el is None:
                continue
            parent = parent_el.attrib.get("link", "")
            child = child_el.attrib.get("link", "")
            if parent not in link_names or child not in link_names:
                continue
            joint = {
                "name": joint_el.attrib.get("name", ""),
                "type": joint_el.attrib.get("type", "fixed"),
                "parent": parent,
                "child": child,
                "origin": self._parse_origin(joint_el.find("origin")),
                "axis": _vec3(
                    joint_el.find("axis").attrib.get("xyz") if joint_el.find("axis") is not None else None,
                    [1.0, 0.0, 0.0],
                ),
            }
            self._joints.append(joint)
            self._children_by_parent[parent].append(joint)
            child_links.add(child)

        roots = [name for name in link_names if name and name not in child_links]
        if not roots:
            raise ValueError("could not determine URDF root link")
        self._root_link = "world" if "world" in roots else sorted(roots)[0]

        # Map the seven actuated joints in kinematic tree order to sensed_pos[0:7].
        actuated = []

        def walk(link_name):
            for joint in self._children_by_parent.get(link_name, []):
                if joint["type"] in ("revolute", "continuous", "prismatic"):
                    actuated.append(joint["name"])
                walk(joint["child"])

        walk(self._root_link)
        for idx, name in enumerate(actuated[:7]):
            self._actuated_joint_index[name] = idx

        if len(self._actuated_joint_index) < 7:
            raise ValueError(
                f"only {len(self._actuated_joint_index)} actuated joints found; expected 7"
            )

        self._robot_description_path = path
        self._joint_positions = list(self._pending_joint_positions)
        self._last_rendered_joint_positions = list(self._joint_positions)
        self._apply_joint_transforms(render=False)
        self.reset_camera()
        return {
            "path": str(path),
            "links": len(links),
            "joints": len(self._joints),
            "actuated_joints": len(self._actuated_joint_index),
            "visuals": loaded_visuals,
            "missing_meshes": list(self._missing_meshes),
        }

    # ------------------------------------------------------------------
    # Kinematics / rendering
    # ------------------------------------------------------------------
    @staticmethod
    def _write_vtk_matrix(vtk_matrix, matrix):
        # Reuse one vtkMatrix4x4 per actor.  Allocating matrices at every state
        # sample caused excessive Python/VTK churn in the previous version.
        for r in range(4):
            for c in range(4):
                vtk_matrix.SetElement(r, c, matrix[r][c])
        vtk_matrix.Modified()

    def _apply_joint_transforms(self, render=True):
        if not self._vtk_ok or not self._root_link:
            return

        world = {self._root_link: _identity()}

        def walk(link_name):
            parent_world = world[link_name]
            for joint in self._children_by_parent.get(link_name, []):
                transform = _matmul(parent_world, joint["origin"])
                q_index = self._actuated_joint_index.get(joint["name"])
                if q_index is not None and q_index < len(self._joint_positions):
                    q_deg = float(self._joint_positions[q_index])
                    if joint["type"] in ("revolute", "continuous"):
                        transform = _matmul(
                            transform,
                            _axis_angle_matrix(joint["axis"], math.radians(q_deg)),
                        )
                    elif joint["type"] == "prismatic":
                        axis = joint["axis"]
                        transform = _matmul(
                            transform,
                            _translation_matrix([axis[0] * q_deg, axis[1] * q_deg, axis[2] * q_deg]),
                        )
                world[joint["child"]] = transform
                walk(joint["child"])

        walk(self._root_link)

        for link_name, visuals in self._link_visuals.items():
            link_world = world.get(link_name, _identity())
            for visual in visuals:
                matrix = _matmul(link_world, visual["origin"])
                matrix = _matmul(matrix, _scale_matrix(visual["scale"]))
                self._write_vtk_matrix(visual["vtk_matrix"], matrix)

        if render and self.isVisible():
            # Do not ResetCameraClippingRange on every robot-state sample.
            # The camera is fitted when the model is loaded/reset.
            self.vtk_widget.GetRenderWindow().Render()

    def _render_tick(self):
        if not self._live_enabled or not self._vtk_ok or self._robot_description_path is None:
            return
        pending = list(self._pending_joint_positions)
        last = self._last_rendered_joint_positions
        if last is not None:
            if max(abs(a - b) for a, b in zip(pending, last)) < MODEL_RENDER_EPSILON_DEG:
                return
        self._joint_positions = pending
        self._last_rendered_joint_positions = list(pending)
        self._apply_joint_transforms(render=True)

    def set_live_enabled(self, enabled):
        self._live_enabled = bool(enabled)
        if self._live_enabled:
            self._last_rendered_joint_positions = None

    def set_joint_positions(self, positions):
        values = [float(x) for x in list(positions[:7])]
        if len(values) < 7:
            values += [0.0] * (7 - len(values))
        # Store only the newest sample; never call Render() from this slot.
        self._pending_joint_positions = values

    # ------------------------------------------------------------------
    # Static mesh fallback
    # ------------------------------------------------------------------
    def load_model(self, file_path):
        self._require_vtk()
        path = Path(file_path).expanduser().resolve()
        if not path.exists():
            raise FileNotFoundError(str(path))
        reader = self._reader_for_mesh(path)
        if reader is None:
            raise ValueError("Unsupported mesh. Supported: .stl, .obj, .ply, .vtk")
        reader.SetFileName(str(path))
        reader.Update()
        mapper = self._vtk_mapper_cls()
        mapper.SetInputConnection(reader.GetOutputPort())
        actor = self._vtk_actor_cls()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(0.72, 0.74, 0.78)
        self._clear_scene()
        self._static_actor = actor
        self.renderer.AddActor(actor)
        self.reset_camera()
        return str(path)

    def _scene_center_and_span(self):
        bounds = self.renderer.ComputeVisiblePropBounds()
        if not bounds or len(bounds) != 6 or bounds[0] > bounds[1]:
            return (0.0, 0.0, 0.0), 1.0
        center = (
            0.5 * (bounds[0] + bounds[1]),
            0.5 * (bounds[2] + bounds[3]),
            0.5 * (bounds[4] + bounds[5]),
        )
        dx = bounds[1] - bounds[0]
        dy = bounds[3] - bounds[2]
        dz = bounds[5] - bounds[4]
        span = max(math.sqrt(dx * dx + dy * dy + dz * dz), 0.1)
        return center, span

    def set_camera_view(self, preset):
        if not self._vtk_ok:
            return
        preset = str(preset).lower()
        center, span = self._scene_center_and_span()
        d = span * VIEW_DISTANCE_FACTOR
        views = {
            "front": ((0.0, -d, 0.0), (0.0, 0.0, 1.0)),
            "rear": ((0.0, d, 0.0), (0.0, 0.0, 1.0)),
            "left": ((-d, 0.0, 0.0), (0.0, 0.0, 1.0)),
            "right": ((d, 0.0, 0.0), (0.0, 0.0, 1.0)),
            "top": ((0.0, 0.0, d), (0.0, 1.0, 0.0)),
            "bottom": ((0.0, 0.0, -d), (0.0, 1.0, 0.0)),
            "iso": ((d, -d, d * 0.8), (0.0, 0.0, 1.0)),
        }
        offset, view_up = views.get(preset, views["iso"])
        camera = self.renderer.GetActiveCamera()
        camera.SetFocalPoint(*center)
        camera.SetPosition(center[0] + offset[0], center[1] + offset[1], center[2] + offset[2])
        camera.SetViewUp(*view_up)
        camera.OrthogonalizeViewUp()
        self.renderer.ResetCameraClippingRange()
        self.vtk_widget.GetRenderWindow().Render()

    def orbit_camera(self, azimuth_deg=0.0, elevation_deg=0.0):
        if not self._vtk_ok:
            return
        camera = self.renderer.GetActiveCamera()
        if azimuth_deg:
            camera.Azimuth(float(azimuth_deg))
        if elevation_deg:
            camera.Elevation(float(elevation_deg))
        camera.OrthogonalizeViewUp()
        self.renderer.ResetCameraClippingRange()
        self.vtk_widget.GetRenderWindow().Render()

    def zoom_camera(self, factor):
        if not self._vtk_ok:
            return
        factor = max(0.2, min(5.0, float(factor)))
        camera = self.renderer.GetActiveCamera()
        if camera.GetParallelProjection():
            camera.SetParallelScale(camera.GetParallelScale() / factor)
        else:
            camera.Dolly(factor)
        self.renderer.ResetCameraClippingRange()
        self.vtk_widget.GetRenderWindow().Render()

    def pan_camera(self, horizontal=0.0, vertical=0.0):
        """Pan in screen coordinates; positive horizontal=right, vertical=up."""
        if not self._vtk_ok:
            return
        camera = self.renderer.GetActiveCamera()
        pos = camera.GetPosition()
        focal = camera.GetFocalPoint()
        up = camera.GetViewUp()
        direction = [focal[i] - pos[i] for i in range(3)]
        dnorm = math.sqrt(sum(v * v for v in direction)) or 1.0
        direction = [v / dnorm for v in direction]
        unorm = math.sqrt(sum(v * v for v in up)) or 1.0
        upn = [v / unorm for v in up]
        right = [
            direction[1] * upn[2] - direction[2] * upn[1],
            direction[2] * upn[0] - direction[0] * upn[2],
            direction[0] * upn[1] - direction[1] * upn[0],
        ]
        rnorm = math.sqrt(sum(v * v for v in right)) or 1.0
        right = [v / rnorm for v in right]
        amount = dnorm * 0.08
        delta = [
            amount * (float(horizontal) * right[i] + float(vertical) * upn[i])
            for i in range(3)
        ]
        camera.SetPosition(*(pos[i] + delta[i] for i in range(3)))
        camera.SetFocalPoint(*(focal[i] + delta[i] for i in range(3)))
        self.renderer.ResetCameraClippingRange()
        self.vtk_widget.GetRenderWindow().Render()

    def reset_camera(self):
        if not self._vtk_ok:
            return
        self.renderer.ResetCamera()
        self.set_camera_view("iso")
