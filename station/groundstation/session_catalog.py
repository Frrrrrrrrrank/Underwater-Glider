"""索引现有 Web 与 CLI 会话；只读元信息，不改动原始实验文件。"""

from __future__ import annotations

import json
import re
import stat
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, Optional


_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,159}\Z")
_DIRECTORY = re.compile(r"(?:AUV2_)?[0-9]{8}_[0-9]{6}[A-Za-z0-9_-]*\Z")
_EXTENSIONS = {".csv", ".json", ".jsonl", ".log"}
_READ_LIMIT = 64 * 1024


def _ordinary(path: Path) -> bool:
    """跳过符号链接及 Windows junction，索引范围只含明确配置的目录。"""
    try:
        info = path.lstat()
        return not (stat.S_ISLNK(info.st_mode) or
                    getattr(info, "st_file_attributes", 0) & 0x400)
    except OSError:
        return False


def _json_object(raw: bytes) -> dict:
    try:
        value = json.loads(raw)
        return value if isinstance(value, dict) else {}
    except (ValueError, UnicodeError):
        return {}


def _text(*values) -> Optional[str]:
    """损坏或旧版摘要的单个字段不能破坏整个历史列表。"""
    return next((value for value in values if isinstance(value, str) and value), None)


def _count(*values) -> Optional[int]:
    return next((value for value in values if type(value) is int and value >= 0), None)


class SessionCatalog:
    """目录名作为稳定索引；每次只读取摘要和事件文件首尾的有限字节。"""

    def __init__(self, roots: Dict[str, Path], active: Optional[Callable[[], dict]] = None):
        self.roots = {key: Path(path).resolve() for key, path in roots.items()}
        self.active = active or (lambda: {})

    def _directory(self, source: str, name: str) -> Path:
        root = self.roots.get(source)
        if root is None or not _DIRECTORY.fullmatch(name):
            raise FileNotFoundError("未找到会话")
        directory = root / name
        if (not _ordinary(directory) or not directory.is_dir()
                or directory.resolve().parent != root):
            raise FileNotFoundError("未找到会话")
        return directory

    def file(self, source: str, name: str, filename: str) -> Path:
        directory = self._directory(source, name)
        if not _NAME.fullmatch(filename) or Path(filename).suffix not in _EXTENSIONS:
            raise FileNotFoundError("未找到记录文件")
        path = directory / filename
        if (not _ordinary(path) or not path.is_file()
                or path.resolve().parent != directory.resolve()):
            raise FileNotFoundError("未找到记录文件")
        return path

    def _metadata(self, source: str, directory: Path) -> dict:
        start, end, summary = {}, {}, {}
        try:
            path = self.file(source, directory.name, "session.json")
            with path.open("rb") as handle:
                summary = _json_object(handle.read(_READ_LIMIT))
        except OSError:
            pass
        try:
            path = self.file(source, directory.name, "events.jsonl")
            with path.open("rb") as handle:
                head = handle.read(_READ_LIMIT)
                handle.seek(max(0, path.stat().st_size - _READ_LIMIT))
                tail = handle.read(_READ_LIMIT)
            for line in head.splitlines():
                event = _json_object(line)
                if event.get("type") == "session.started":
                    start = event
                    break
            for line in reversed(tail.splitlines()):
                event = _json_object(line)
                if event.get("type") == "session.ended":
                    end = event
                    break
        except OSError:
            pass
        active = self.active()
        same_active = (source == "web" and isinstance(active.get("directory"), str)
                       and Path(active["directory"]).resolve() == directory.resolve())
        is_active = same_active and active.get("status") in {"starting", "recording"}
        has_error = same_active and active.get("status") == "error"
        # 部分写入或旧版summary缺字段时仍可使用Web结束事件的明确结论。
        complete = summary.get("complete")
        if type(complete) is not bool:
            complete = end.get("complete")
        return {
            "source": source, "name": directory.name,
            "session_id": _text(summary.get("session_id"), start.get("session_id")),
            "started_at": _text(summary.get("started_iso"), start.get("received_at")),
            "ended_at": _text(summary.get("stopped_iso"), end.get("received_at")),
            "status": "recording" if is_active else "incomplete" if has_error else "complete" if complete is True
                      else "incomplete" if complete is False else "unknown",
            "dropped_records": _count(active.get("dropped_records") if same_active else None,
                                      summary.get("dropped_records"), end.get("dropped_records")),
            "last_error": _text(active.get("last_error") if same_active else None,
                                summary.get("last_error"), end.get("last_error")),
        }

    def _started_key(self, source: str, directory: Path) -> float:
        """跨来源按含时区的开始时间排序，只读小摘要或首条事件，不扫描遥测。"""
        for filename, field in (("session.json", "started_iso"), ("events.jsonl", "received_at")):
            try:
                with self.file(source, directory.name, filename).open("rb") as handle:
                    raw = handle.readline(_READ_LIMIT) if filename.endswith("jsonl") else handle.read(_READ_LIMIT)
                value = _json_object(raw).get(field)
                if isinstance(value, str):
                    return datetime.fromisoformat(value.replace("Z", "+00:00")).timestamp()
            except (OSError, ValueError, OverflowError):
                pass
        # 摘要尚未写完时用目录时间占位；下一次刷新会采用实际开始时刻。
        return directory.stat().st_mtime

    def list(self, *, offset: int = 0, limit: int = 50) -> dict:
        if type(offset) is not int or offset < 0 or type(limit) is not int or not 1 <= limit <= 100:
            raise ValueError("会话分页参数无效")
        candidates = []
        for source, root in self.roots.items():
            if not root.is_dir():
                continue
            for path in root.iterdir():
                if _DIRECTORY.fullmatch(path.name) and _ordinary(path) and path.is_dir():
                    candidates.append((self._started_key(source, path), path.name, source, path))
        candidates.sort(reverse=True)
        return {"total": len(candidates), "offset": offset, "limit": limit,
                "sessions": [self._metadata(source, path)
                             for _, _, source, path in candidates[offset:offset + limit]]}

    def detail(self, source: str, name: str) -> dict:
        directory = self._directory(source, name)
        result = self._metadata(source, directory)
        files = []
        for candidate in sorted(directory.iterdir()):
            try:
                path = self.file(source, name, candidate.name)
                files.append({"name": path.name, "bytes": path.stat().st_size})
            except OSError:
                continue
        result["files"] = files
        return result
