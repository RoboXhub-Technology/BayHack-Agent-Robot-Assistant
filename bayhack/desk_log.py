"""Atomic camera-only desk measurements. No images, robot poses or calibration."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import stat
import tempfile


MAX_EVENTS = 200


def _check_parent(path, *, create=False):
    # Check each component before descending, including Windows junctions.
    for folder in reversed(path.parents):
        try:
            info = folder.lstat()
        except FileNotFoundError:
            if not create:
                raise
            folder.mkdir(exist_ok=True)
            info = folder.lstat()
        if (not stat.S_ISDIR(info.st_mode) or
                getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT):
            raise ValueError(f"采样目录不能是链接或特殊文件，{folder}")


class DeskLog:
    """Keep the last successfully published event list readable on interruption."""

    def __init__(self, path: Path | None, *, count: int, lift_mm: float, tolerance_mm: float):
        now = datetime.now(timezone.utc)
        if path is None:
            path = Path("runs") / now.strftime("desk-%Y%m%dT%H%M%S-%fZ.json")
        self.path = Path(path).absolute()
        if self.path.suffix.lower() != ".json":
            raise ValueError("桌面采样记录需要 .json 文件名")
        self._initial = {
            "schema": "bayhack.desk-session.v1", "started_utc": now.isoformat(),
            "coordinate_frame": "camera_optical", "height_reference": "fitted_table_plane",
            "height_unit": "mm", "robot_motion": False, "handeye_calibration": False,
            "settings": {"count": count, "lift_mm": lift_mm, "tolerance_mm": tolerance_mm},
            "complete": False, "events": [],
        }
        self._snapshot = None

    def __enter__(self):
        self._publish(self._initial, create=True)
        return self

    def __exit__(self, *_):
        self._snapshot = None

    def record(self, event: dict):
        if self._snapshot is None:
            raise RuntimeError("桌面采样记录未打开")
        data = json.loads(self._snapshot)
        if data["complete"]:
            raise ValueError("本次桌面采样已完成")
        if len(data["events"]) >= MAX_EVENTS:
            raise ValueError(f"桌面采样最多保存 {MAX_EVENTS} 条事件")
        data["events"].append(event)
        data["complete"] = event.get("kind") == "done"
        self._publish(data, create=False)

    def _check_current(self):
        info = self.path.lstat()
        if (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1
                or getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT
                or not os.path.samestat(info, self._identity)
                or info.st_size != len(self._snapshot) or self.path.read_bytes() != self._snapshot):
            raise ValueError(f"采样记录被更改或替换，拒绝覆盖 {self.path}")

    def _publish(self, data, *, create):
        raw = (json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n").encode()
        _check_parent(self.path, create=create)
        # Stage a complete file on the same filesystem before publishing it.
        with tempfile.TemporaryDirectory(dir=self.path.parent) as directory:
            draft = Path(directory) / "session.json"
            with draft.open("xb") as file:
                file.write(raw)
                file.flush()
                os.fsync(file.fileno())
                identity = os.fstat(file.fileno())
            if create:
                # Atomic no-clobber publication, even for a dangling symlink.
                if os.name == "nt":
                    draft.rename(self.path)
                else:
                    os.link(draft, self.path)
            else:
                self._check_current()
                os.replace(draft, self.path)
            self._identity, self._snapshot = identity, raw
