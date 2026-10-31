"""Discovery, validation, and cache preparation for visualization assets."""

import json
import os
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

from ..config import ROBOT_DESCRIPTION_PATH
from .model import RobotDescriptionLoader


class VisualizationAssetError(RuntimeError):
    """Raised when the required robot model or mesh assets are unavailable."""


class VisualizationAssets:
    PORTABLE_URDF = "kr810_portable.urdf"
    ONROBOT_MESH = Path("meshes/kassow_description/meshes/onrobot/onrobot_assembly_gui.stl")

    def __init__(self, project_root=None, cache_root=None, home=None):
        self.project_root = Path(project_root or Path(__file__).resolve().parents[2])
        self.home = Path(home or Path.home())
        if cache_root is None:
            cache_base = Path(os.environ.get("XDG_CACHE_HOME", self.home / ".cache"))
            cache_root = cache_base / "kr810_control" / "visualization"
        self.cache_root = Path(cache_root)
        self.source_bundle_dir = self.project_root / "models" / "kr810"
        self.cache_bundle_dir = self.cache_root / "kr810"

    @property
    def source_bundle_path(self):
        return self.source_bundle_dir / self.PORTABLE_URDF

    @property
    def cache_bundle_path(self):
        return self.cache_bundle_dir / self.PORTABLE_URDF

    def bundled_model_path(self):
        if self.source_bundle_path.is_file():
            return self.source_bundle_path
        return self.cache_bundle_path

    def has_bundled_model(self):
        return self.bundled_model_path().is_file()

    def validate_bundle(self, bundle_path=None):
        path = Path(bundle_path or self.bundled_model_path()).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f"KR810 visualization description is missing: {path}")
        robot = RobotDescriptionLoader.parse(path)
        missing = []
        for element in list(robot.iter("mesh")) + list(robot.iter("texture")):
            uri = element.attrib.get("filename", "").strip()
            resolved = self.resolve_uri(uri, path)
            if uri and (resolved is None or not resolved.is_file()):
                missing.append(uri)
        if missing:
            raise VisualizationAssetError(
                f"KR810 visualization bundle has {len(missing)} missing asset(s): {missing[0]}"
            )
        return path

    def known_description_candidates(self):
        exact = [
            self.source_bundle_path,
            self.cache_bundle_path,
            self.home / "kassow_ws/src/kassow_description/urdf/kr810.urdf.xacro",
            self.home / "kassow_ws/src/kassow_description/urdf/kr810_with_onrobot.urdf.xacro",
            self.home / "Downloads/kr810_with_onrobot_rviz_ready.xacro",
            self.home / "Downloads/kr810_with_onrobot.urdf.xacro",
        ]
        configured = str(ROBOT_DESCRIPTION_PATH).strip()
        if configured:
            exact.insert(0, Path(configured).expanduser())
        candidates, seen = [], set()
        for path in exact:
            path = path.expanduser()
            if path.is_file() and path not in seen:
                seen.add(path)
                candidates.append(path)
        discovered = []
        for root in (self.home / "kassow_ws/src", self.home / "dew_ws/src"):
            if not root.exists():
                continue
            for pattern in ("*kr810*.urdf.xacro", "*kr810*.xacro", "*kr810*.urdf"):
                for path in root.rglob(pattern):
                    if path.is_file() and path not in seen:
                        seen.add(path)
                        discovered.append(path)

        def score(path):
            text, name = str(path).lower(), path.name.lower()
            value = 5000 if path in (self.source_bundle_path, self.cache_bundle_path) else 0
            value += 1000 if "kassow_description/urdf/kr810.urdf.xacro" in text else 0
            value += 250 if "onrobot" in name or "onrobot" in text else 0
            value += 150 if "kassow_description" in text else 0
            value += 120 if name == "kr810.urdf.xacro" else 0
            value -= 300 if "kr810_description.urdf.xacro" in name else 0
            value -= 500 if "backup" in text or "before_" in text else 0
            return value

        candidates.extend(sorted(discovered, key=score, reverse=True))
        return candidates

    def workspace_description_candidate(self):
        bundled = {self.source_bundle_path.resolve(), self.cache_bundle_path.resolve()}
        for path in self.known_description_candidates():
            try:
                resolved = Path(path).expanduser().resolve()
            except Exception:
                continue
            if resolved not in bundled and resolved.is_file():
                return resolved
        return None

    def resolve_uri(self, uri, description_path):
        description_path = Path(description_path)
        if uri.startswith("file://"):
            return Path(uri[7:]).expanduser().resolve()
        if not uri.startswith("package://"):
            path = Path(uri).expanduser()
            return (description_path.parent / path if not path.is_absolute() else path).resolve()
        package, separator, relative = uri[len("package://"):].partition("/")
        if not package or not separator or not relative:
            return None
        try:
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory(package)) / relative
            if path.exists():
                return path.resolve()
        except Exception:
            pass
        roots = {
            "kassow_description": [self.home / "kassow_ws/src/kassow_description"],
            "kassow_kord_description": [
                self.home / "kassow_ws/src/kassow_kord_driver/kassow_kord_description",
                self.home / "kassow_ws/src/kassow_kord_description",
            ],
            "kr_description": [self.home / "dew_ws/src/kassow-ros2/kr_description"],
        }
        for root in roots.get(package, []):
            path = root / relative
            if path.exists():
                return path.resolve()
        return None

    def prepare_bundle(self, source_path=None):
        """Create a portable bundle in the user cache, never in a ROS install tree."""
        source = Path(source_path).expanduser().resolve() if source_path else self.workspace_description_candidate()
        if source is None or not source.is_file():
            raise FileNotFoundError("No workspace KR810 description found to bundle")
        robot = RobotDescriptionLoader.parse(source)
        temporary = self.cache_root / "kr810_building"
        if temporary.exists():
            shutil.rmtree(temporary)
        (temporary / "meshes").mkdir(parents=True, exist_ok=True)
        copied, total_bytes, asset_count = [], 0, 0
        for tag in ("mesh", "texture"):
            for element in robot.iter(tag):
                uri = element.attrib.get("filename", "").strip()
                if not uri:
                    continue
                resolved = self.resolve_uri(uri, source)
                if resolved is None or not resolved.is_file():
                    raise FileNotFoundError(f"Cannot resolve model asset: {uri}")
                if uri.startswith("package://"):
                    relative = Path(uri[len("package://"):])
                else:
                    relative = Path("local") / resolved.name
                    candidate = temporary / "meshes" / relative
                    if candidate.exists() and candidate.resolve() != resolved.resolve():
                        relative = Path("local") / f"{resolved.stem}_{abs(hash(str(resolved))) & 0xfffffff:x}{resolved.suffix}"
                destination = temporary / "meshes" / relative
                destination.parent.mkdir(parents=True, exist_ok=True)
                if not destination.exists():
                    shutil.copy2(resolved, destination)
                    size = destination.stat().st_size
                    total_bytes += size
                    copied.append({"source": str(resolved), "dest": str(Path("meshes") / relative), "bytes": size})
                element.set("filename", (Path("meshes") / relative).as_posix())
                asset_count += 1
        try:
            ET.indent(robot, space="  ")
        except AttributeError:
            pass
        ET.ElementTree(robot).write(temporary / self.PORTABLE_URDF, encoding="utf-8", xml_declaration=True)
        manifest = {
            "source_description": str(source), "portable_urdf": self.PORTABLE_URDF,
            "referenced_assets": asset_count, "copied_files": len(copied),
            "copied_bytes": total_bytes, "files": copied,
        }
        (temporary / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        if self.cache_bundle_dir.exists():
            shutil.rmtree(self.cache_bundle_dir)
        temporary.rename(self.cache_bundle_dir)
        return {"path": str(self.cache_bundle_path), "source": str(source),
                "assets": asset_count, "files": len(copied), "bytes": total_bytes}
