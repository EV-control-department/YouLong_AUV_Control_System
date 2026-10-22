"""Runtime data directory helpers for the YouLong agent (``youlong/``).

Implements the path resolution / atomic-write / retention rules frozen in
``youlong/README.md`` §2 and plan §11.3:

* default root ``<repo-root>/youlong`` (walk up to ``.git`` — never count
  ``__file__`` levels, same lesson as ``vision._find_repo_root``);
* ``YOULONG_DATA_DIR`` env var overrides the auto-detected value;
* explicit parameter overrides everything (ROS param ``youlong_root``);
* real-vehicle fallback ``~/.ros/youlong`` when no repo root is found;
* unwritable directory degrades to logging only — it must **not** affect motion
  or safety.

All writes are atomic (tmp file + ``os.replace``) or append-only (``.jsonl``).
This module is pure stdlib and importable without ROS.
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import shutil
import tempfile
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping, Optional, Union

__all__ = [
    "ENV_DATA_DIR",
    "DEFAULT_EPISODE_KEEP",
    "DEFAULT_EPISODE_MAX_BYTES",
    "LOG_FILE_MAX_BYTES",
    "LOG_FILES_KEEP",
    "find_repo_root",
    "default_fallback_root",
    "resolve_data_root",
    "resolve_writable_data_root",
    "ensure_layout",
    "new_episode_dir",
    "iso_now",
    "atomic_write_json",
    "atomic_write_text",
    "atomic_write_bytes",
    "append_jsonl",
    "read_json",
    "read_jsonl",
    "dir_size_bytes",
    "prune_episodes",
    "rotate_log_file",
    "clean_tmp",
]

log = logging.getLogger(__name__)

ENV_DATA_DIR = "YOULONG_DATA_DIR"
EPISODES_DIRNAME = "episodes"
DEFAULT_EPISODE_KEEP = 30
DEFAULT_EPISODE_MAX_BYTES = 2 * 1024 ** 3          # 2 GB
LOG_FILE_MAX_BYTES = 20 * 1024 ** 2               # 20 MB
LOG_FILES_KEEP = 5

_EPISODE_ID_RE = re.compile(r"^\d{4}-\d{2}-\d{2}T\d{2}-\d{2}-\d{2}(_.*)?$")
_SAFE_ID_RE = re.compile(r"[^A-Za-z0-9_.\-T]+")
_SLUG_RE = re.compile(r"[^a-z0-9]+")


# ---------------------------------------------------------------------------
# Path resolution
# ---------------------------------------------------------------------------

def find_repo_root(start: Optional[Union[str, Path]] = None) -> Optional[Path]:
    """Walk up from ``start`` (default: this source file) looking for ``.git``."""
    current = Path(start).resolve() if start is not None else Path(__file__).resolve()
    if current.is_file():
        current = current.parent
    for candidate in (current, *current.parents):
        if (candidate / ".git").exists():
            return candidate
    return None


def default_fallback_root() -> Path:
    """Real-vehicle fallback when no repository/youlong root is writable."""
    return Path.home() / ".ros" / "youlong"


def resolve_data_root(
    root: Optional[Union[str, Path]] = None,
    *,
    env: Optional[Mapping[str, str]] = None,
    repo_root: Optional[Union[str, Path]] = None,
    fallback: Optional[Union[str, Path]] = None,
) -> Path:
    """Resolve the ``youlong`` data root (no IO, no existence checks).

    Precedence: explicit ``root`` > ``YOULONG_DATA_DIR`` > ``<repo>/youlong`` >
    ``~/.ros/youlong`` (or the explicit ``fallback``).
    """
    if root is not None and str(root).strip():
        return Path(root).expanduser()
    environment = os.environ if env is None else env
    env_value = environment.get(ENV_DATA_DIR) if environment is not None else None
    if env_value and str(env_value).strip():
        return Path(str(env_value)).expanduser()
    repo = Path(repo_root).expanduser() if repo_root is not None else find_repo_root()
    if repo is not None:
        return repo / "youlong"
    return Path(fallback).expanduser() if fallback is not None else default_fallback_root()


def probe_writable(directory: Union[str, Path]) -> bool:
    """Create ``directory`` if needed and verify it is actually writable."""
    path = Path(directory)
    try:
        path.mkdir(parents=True, exist_ok=True)
        fd, probe = tempfile.mkstemp(prefix=".write_test_", dir=str(path))
        os.close(fd)
        os.unlink(probe)
        return True
    except OSError as exc:
        log.warning("youlong directory not writable (%s): %s", path, exc)
        return False


def resolve_writable_data_root(
    root: Optional[Union[str, Path]] = None,
    *,
    env: Optional[Mapping[str, str]] = None,
    repo_root: Optional[Union[str, Path]] = None,
    fallback: Optional[Union[str, Path]] = None,
) -> tuple:
    """Resolve + create the data root, degrading to the fallback if unwritable.

    Returns ``(path, writable)``.  Even when both candidates fail this returns a
    path (the preferred one) and ``writable=False`` so the caller can keep running
    with logging-only degradation.
    """
    preferred = resolve_data_root(root, env=env, repo_root=repo_root, fallback=fallback)
    if probe_writable(preferred):
        return preferred, True
    fallback_root = Path(fallback).expanduser() if fallback is not None else default_fallback_root()
    if fallback_root != preferred and probe_writable(fallback_root):
        log.warning("falling back to data root %s (preferred %s unwritable)",
                    fallback_root, preferred)
        return fallback_root, True
    log.error("no writable youlong data root (preferred %s); logging-only mode",
              preferred)
    return preferred, False


def ensure_layout(root: Union[str, Path]) -> bool:
    """Create the standard ``youlong/`` sub-directories; ``False`` on failure."""
    root = Path(root)
    try:
        for name in (EPISODES_DIRNAME, "memory", "memory/skills", "reports",
                     "logs", "tmp"):
            (root / name).mkdir(parents=True, exist_ok=True)
        return True
    except OSError as exc:
        log.warning("cannot create youlong layout under %s: %s", root, exc)
        return False


def iso_now(now: Optional[float] = None) -> str:
    """ISO-8601 local timestamp with timezone (e.g. ``2026-10-20T18:30:00.000+08:00``)."""
    moment = datetime.fromtimestamp(time.time() if now is None else float(now))
    return moment.astimezone().isoformat(timespec="milliseconds")


def _sanitize_episode_id(episode_id: str) -> str:
    cleaned = _SAFE_ID_RE.sub("-", str(episode_id)).strip("-.")
    cleaned = cleaned.replace("/", "-").replace("\\", "-")
    if not cleaned or cleaned in (".", ".."):
        raise ValueError(f"invalid episode_id: {episode_id!r}")
    return cleaned[:120]


def _sanitize_slug(slug: str) -> str:
    cleaned = _SLUG_RE.sub("-", str(slug or "").strip().lower()).strip("-")
    return cleaned[:40]


def new_episode_dir(
    root: Union[str, Path],
    episode_id: Optional[str] = None,
    *,
    mission_slug: str = "",
    now: Optional[float] = None,
) -> Path:
    """Create ``<root>/episodes/<id>/`` and return the episode directory.

    The default id is a local-time sortable prefix plus an optional mission slug
    (``2026-10-20T18-30-00_sauvc-run1``, ``youlong/README.md`` §1).  Collisions
    get a ``_2`` / ``_3`` suffix instead of overwriting an existing episode.
    """
    root = Path(root)
    episodes = root / EPISODES_DIRNAME
    episodes.mkdir(parents=True, exist_ok=True)
    if episode_id is not None:
        base_id = _sanitize_episode_id(episode_id)
    else:
        moment = datetime.fromtimestamp(time.time() if now is None else float(now))
        base_id = moment.astimezone().strftime("%Y-%m-%dT%H-%M-%S")
        slug = _sanitize_slug(mission_slug)
        if slug:
            base_id = f"{base_id}_{slug}"
    candidate = episodes / base_id
    suffix = 2
    while candidate.exists():
        candidate = episodes / f"{base_id}_{suffix}"
        suffix += 1
    candidate.mkdir(parents=True, exist_ok=False)
    return candidate


# ---------------------------------------------------------------------------
# JSON serialization helpers
# ---------------------------------------------------------------------------

def _json_default(value: Any) -> Any:
    # numpy scalars / ROS-ish objects -> JSON-safe primitives.
    for attr in ("item", "tolist"):
        method = getattr(value, attr, None)
        if callable(method):
            try:
                return method()
            except Exception:  # noqa: BLE001
                break
    return str(value)


def _sanitize_nonfinite(value: Any) -> Any:
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, Mapping):
        return {str(key): _sanitize_nonfinite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, set)):
        return [_sanitize_nonfinite(item) for item in value]
    return value


def _dump_json(obj: Any, indent: Optional[int] = None) -> str:
    sanitized = _sanitize_nonfinite(obj)
    kwargs = {"ensure_ascii": False, "default": _json_default,
              "allow_nan": False, "sort_keys": False}
    if indent is not None:
        kwargs["indent"] = int(indent)
    else:
        kwargs["separators"] = (",", ":")
    return json.dumps(sanitized, **kwargs)


# ---------------------------------------------------------------------------
# Atomic writes / append-only JSONL
# ---------------------------------------------------------------------------

def atomic_write_text(path: Union[str, Path], text: str, *,
                      durable: bool = False) -> bool:
    """Write ``text`` atomically (same-directory tmp + ``os.replace``)."""
    path = Path(path)
    tmp_path = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp",
                                        dir=str(path.parent))
        tmp_path = Path(tmp_name)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(text)
            handle.flush()
            if durable:
                os.fsync(handle.fileno())
        os.replace(tmp_path, path)
        tmp_path = None
        return True
    except OSError as exc:
        log.warning("atomic write failed for %s: %s", path, exc)
        return False
    finally:
        if tmp_path is not None:
            try:
                tmp_path.unlink()
            except OSError:
                pass


def atomic_write_bytes(path: Union[str, Path], data: bytes, *,
                       durable: bool = False) -> bool:
    """Write bytes atomically (used for sampled episode images)."""
    path = Path(path)
    tmp_path = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp",
                                        dir=str(path.parent))
        tmp_path = Path(tmp_name)
        with os.fdopen(fd, "wb") as handle:
            handle.write(bytes(data))
            handle.flush()
            if durable:
                os.fsync(handle.fileno())
        os.replace(tmp_path, path)
        tmp_path = None
        return True
    except OSError as exc:
        log.warning("atomic write failed for %s: %s", path, exc)
        return False
    finally:
        if tmp_path is not None:
            try:
                tmp_path.unlink()
            except OSError:
                pass


def atomic_write_json(path: Union[str, Path], obj: Any, *,
                      indent: int = 2, durable: bool = False) -> bool:
    """Atomically write a JSON document (NaN/Inf become ``null``, no trailing junk)."""
    try:
        text = _dump_json(obj, indent=indent) + "\n"
    except (TypeError, ValueError) as exc:
        log.warning("cannot serialize JSON for %s: %s", path, exc)
        return False
    return atomic_write_text(path, text, durable=durable)


def append_jsonl(path: Union[str, Path], obj: Any, *,
                 durable: bool = False) -> bool:
    """Append one JSON line (append-only; used for ``decisions.jsonl``)."""
    path = Path(path)
    try:
        line = _dump_json(obj) + "\n"
    except (TypeError, ValueError) as exc:
        log.warning("cannot serialize JSONL line for %s: %s", path, exc)
        return False
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "a", encoding="utf-8") as handle:
            handle.write(line)
            handle.flush()
            if durable:
                os.fsync(handle.fileno())
        return True
    except OSError as exc:
        log.warning("append failed for %s: %s", path, exc)
        return False


def read_json(path: Union[str, Path]) -> Optional[dict]:
    try:
        with open(path, "r", encoding="utf-8") as handle:
            value = json.load(handle)
        return value if isinstance(value, dict) else None
    except (OSError, json.JSONDecodeError, ValueError) as exc:
        log.warning("cannot read JSON %s: %s", path, exc)
        return None


def read_jsonl(path: Union[str, Path]) -> list:
    """Read a JSONL file, skipping (and logging) malformed lines."""
    lines = []
    try:
        with open(path, "r", encoding="utf-8") as handle:
            for number, raw in enumerate(handle, start=1):
                raw = raw.strip()
                if not raw:
                    continue
                try:
                    lines.append(json.loads(raw))
                except (json.JSONDecodeError, ValueError) as exc:
                    log.warning("bad JSONL line %s:%d: %s", path, number, exc)
    except FileNotFoundError:
        # EpisodeLogger probes decisions.jsonl before the first decision writes
        # it; a missing file is simply "no records yet", not an error.
        return []
    except OSError as exc:
        log.warning("cannot read JSONL %s: %s", path, exc)
    return lines


# ---------------------------------------------------------------------------
# Retention
# ---------------------------------------------------------------------------

def dir_size_bytes(path: Union[str, Path]) -> int:
    """Recursive size of ``path`` in bytes (symlinks are not followed)."""
    total = 0
    root = Path(path)
    if not root.exists():
        return 0
    if root.is_file():
        try:
            return root.stat().st_size
        except OSError:
            return 0
    for current, dirs, files in os.walk(root, followlinks=False):
        dirs[:] = [name for name in dirs if not os.path.islink(os.path.join(current, name))]
        for name in files:
            try:
                total += os.path.getsize(os.path.join(current, name))
            except OSError:
                continue
    return total


def prune_episodes(
    episodes_dir: Union[str, Path],
    keep_last: int = DEFAULT_EPISODE_KEEP,
    max_bytes: int = DEFAULT_EPISODE_MAX_BYTES,
) -> list:
    """Delete old episode directories, keeping the newest ``keep_last`` / ≤ ``max_bytes``.

    Only direct child directories of ``episodes_dir`` are candidates (never
    symlinks, never files, never outside the directory).  The newest episode is
    always kept.  Returns the list of removed paths.  Never raises.
    """
    episodes_dir = Path(episodes_dir)
    keep = max(1, int(keep_last))
    try:
        candidates = [
            entry for entry in episodes_dir.iterdir()
            if entry.is_dir() and not entry.is_symlink()
        ]
    except OSError as exc:
        log.warning("cannot list episodes dir %s: %s", episodes_dir, exc)
        return []
    # Episode id prefixes are timestamps, so name order == time order.
    candidates.sort(key=lambda item: item.name, reverse=True)
    removed = []
    kept = 0
    total = 0
    for candidate in candidates:
        size = dir_size_bytes(candidate)
        if kept < keep and (max_bytes <= 0 or kept == 0 or total + size <= max_bytes):
            kept += 1
            total += size
            continue
        try:
            if not candidate.is_relative_to(episodes_dir):
                continue
            shutil.rmtree(candidate)
            removed.append(candidate)
        except (OSError, ValueError) as exc:
            log.warning("cannot prune episode %s: %s", candidate, exc)
    return removed


def rotate_log_file(
    path: Union[str, Path],
    max_bytes: int = LOG_FILE_MAX_BYTES,
    keep: int = LOG_FILES_KEEP,
) -> bool:
    """Size-based log rotation: ``log`` -> ``log.1`` -> ... -> ``log.<keep>``.

    Returns ``True`` when a rotation happened, ``False`` when the file is small
    or the operation failed (never raises).
    """
    path = Path(path)
    keep = max(1, int(keep))
    try:
        if not path.is_file() or path.stat().st_size <= int(max_bytes):
            return False
        for index in range(keep - 1, 0, -1):
            source = path.with_name(f"{path.name}.{index}")
            target = path.with_name(f"{path.name}.{index + 1}")
            if source.exists():
                os.replace(source, target)
        os.replace(path, path.with_name(f"{path.name}.1"))
        return True
    except OSError as exc:
        log.warning("log rotation failed for %s: %s", path, exc)
        return False


def clean_tmp(root: Union[str, Path], max_age_s: Optional[float] = None) -> int:
    """Remove stale files from ``<root>/tmp``; returns the number of removed files."""
    tmp_dir = Path(root) / "tmp"
    removed = 0
    if not tmp_dir.is_dir():
        return 0
    cutoff = None if max_age_s is None else time.time() - max(0.0, float(max_age_s))
    for entry in tmp_dir.iterdir():
        try:
            if entry.is_symlink() or entry.is_dir():
                continue
            if cutoff is not None and entry.stat().st_mtime >= cutoff:
                continue
            entry.unlink()
            removed += 1
        except OSError:
            continue
    return removed
