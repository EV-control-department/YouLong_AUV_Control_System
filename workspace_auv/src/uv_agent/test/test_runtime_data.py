"""Unit tests for :mod:`uv_agent.runtime_data` (youlong path/atomic/retention)."""

from __future__ import annotations

import json
import os
import time
from pathlib import Path

import pytest

from uv_agent import runtime_data as rt


# ---------------------------------------------------------------------------
# Root resolution
# ---------------------------------------------------------------------------

def test_find_repo_root(tmp_path):
    (tmp_path / ".git").mkdir()
    nested = tmp_path / "workspace_auv" / "src"
    nested.mkdir(parents=True)
    assert rt.find_repo_root(nested) == tmp_path
    source = nested / "module.py"
    source.write_text("")
    assert rt.find_repo_root(source) == tmp_path


def test_find_repo_root_git_file(tmp_path):
    (tmp_path / ".git").write_text("gitdir: elsewhere")
    nested = tmp_path / "a"
    nested.mkdir()
    assert rt.find_repo_root(nested) == tmp_path


def test_find_repo_root_none(tmp_path):
    nested = tmp_path / "no-repo"
    nested.mkdir()
    assert rt.find_repo_root(nested) is None


def test_resolve_data_root_precedence(tmp_path, monkeypatch):
    monkeypatch.delenv("YOULONG_DATA_DIR", raising=False)
    repo = tmp_path / "repo"
    repo.mkdir()
    fallback = tmp_path / "fallback"
    env_dir = tmp_path / "env-dir"
    explicit = tmp_path / "explicit"

    assert rt.resolve_data_root(repo_root=repo) == repo / "youlong"
    assert rt.resolve_data_root(repo_root=repo,
                                env={"YOULONG_DATA_DIR": str(env_dir)}) == env_dir
    assert rt.resolve_data_root(explicit) == explicit
    assert rt.resolve_data_root(str(explicit),
                                env={"YOULONG_DATA_DIR": str(env_dir)}) == explicit

    monkeypatch.setattr(rt, "find_repo_root", lambda start=None: None)
    assert rt.resolve_data_root(env={}, fallback=fallback) == fallback
    assert rt.resolve_data_root(env={}) == Path.home() / ".ros" / "youlong"


def test_default_fallback_root():
    assert rt.default_fallback_root() == Path.home() / ".ros" / "youlong"


def test_probe_writable(tmp_path):
    assert rt.probe_writable(tmp_path / "fresh") is True
    assert (tmp_path / "fresh").is_dir()

    blocked = tmp_path / "blocked"
    blocked.mkdir()
    os.chmod(blocked, 0o500)
    try:
        assert rt.probe_writable(blocked / "child") is False
    finally:
        os.chmod(blocked, 0o700)


def test_resolve_writable_data_root_falls_back(tmp_path):
    preferred = tmp_path / "readonly"
    preferred.mkdir()
    os.chmod(preferred, 0o500)
    fallback = tmp_path / "fallback"
    try:
        path, writable = rt.resolve_writable_data_root(
            str(preferred), env={}, fallback=fallback)
        assert path == fallback
        assert writable is True
    finally:
        os.chmod(preferred, 0o700)


def test_resolve_writable_data_root_degraded(tmp_path):
    preferred = tmp_path / "readonly"
    preferred.mkdir()
    os.chmod(preferred, 0o500)
    blocker = tmp_path / "blocker"
    blocker.write_text("not a directory")
    try:
        path, writable = rt.resolve_writable_data_root(
            str(preferred), env={}, fallback=blocker / "child")
        assert path == preferred
        assert writable is False
    finally:
        os.chmod(preferred, 0o700)


def test_ensure_layout(tmp_path):
    assert rt.ensure_layout(tmp_path) is True
    for name in ("episodes", "memory", "memory/skills", "reports", "logs", "tmp"):
        assert (tmp_path / name).is_dir()


# ---------------------------------------------------------------------------
# Episode directories
# ---------------------------------------------------------------------------

def test_new_episode_dir_default_id(tmp_path):
    episode = rt.new_episode_dir(tmp_path)
    assert episode.parent == tmp_path / "episodes"
    assert episode.is_dir()
    assert rt._EPISODE_ID_RE.match(episode.name), episode.name


def test_new_episode_dir_with_slug_and_collisions(tmp_path):
    now = time.mktime((2026, 10, 20, 18, 30, 0, 0, 0, -1))
    first = rt.new_episode_dir(tmp_path, mission_slug="SAUVC Run #1!", now=now)
    assert first.name.endswith("_sauvc-run-1")
    second = rt.new_episode_dir(tmp_path, mission_slug="SAUVC Run #1!", now=now)
    assert second.name.endswith("_2")
    assert first != second and second.is_dir()


def test_new_episode_dir_explicit_id_is_sanitized(tmp_path):
    episode = rt.new_episode_dir(tmp_path, episode_id="../../evil")
    assert episode.parent == tmp_path / "episodes"
    assert episode.name == "evil"
    with pytest.raises(ValueError):
        rt.new_episode_dir(tmp_path, episode_id="...")


# ---------------------------------------------------------------------------
# Atomic JSON / append-only JSONL
# ---------------------------------------------------------------------------

def test_atomic_write_json_roundtrip_and_no_tmp_left(tmp_path):
    target = tmp_path / "nested" / "meta.json"
    assert rt.atomic_write_json(target, {"b": 1, "a": [1, 2]}) is True
    assert json.loads(target.read_text(encoding="utf-8")) == {"b": 1, "a": [1, 2]}
    leftovers = [name for name in os.listdir(target.parent) if ".tmp" in name]
    assert leftovers == []


def test_atomic_write_json_sanitizes_nonfinite_and_weird_types(tmp_path):
    target = tmp_path / "x.json"
    assert rt.atomic_write_json(target, {"nan": float("nan"),
                                         "inf": float("-inf"),
                                         "ok": 1.5}) is True
    data = json.loads(target.read_text(encoding="utf-8"))
    assert data["nan"] is None and data["inf"] is None and data["ok"] == 1.5

    class Weird:
        def __str__(self):
            return "weird"

    assert rt.atomic_write_json(target, {"obj": Weird()}) is True
    assert json.loads(target.read_text(encoding="utf-8"))["obj"] == "weird"


def test_append_jsonl_and_read(tmp_path):
    path = tmp_path / "decisions.jsonl"
    assert rt.append_jsonl(path, {"seq": 0, "x": 1}) is True
    assert rt.append_jsonl(path, {"seq": 1, "x": 2}) is True
    records = rt.read_jsonl(path)
    assert records == [{"seq": 0, "x": 1}, {"seq": 1, "x": 2}]
    assert len(path.read_text(encoding="utf-8").splitlines()) == 2


def test_read_jsonl_skips_bad_lines(tmp_path):
    path = tmp_path / "x.jsonl"
    path.write_text('{"ok": 1}\nnot json\n{"ok": 2}\n', encoding="utf-8")
    assert rt.read_jsonl(path) == [{"ok": 1}, {"ok": 2}]
    assert rt.read_jsonl(tmp_path / "missing.jsonl") == []


def test_read_json_missing(tmp_path):
    assert rt.read_json(tmp_path / "missing.json") is None


def test_atomic_write_bytes(tmp_path):
    target = tmp_path / "images" / "a.jpg"
    assert rt.atomic_write_bytes(target, b"\xff\xd8data\xff\xd9") is True
    assert target.read_bytes() == b"\xff\xd8data\xff\xd9"


def test_writes_to_unwritable_dir_return_false(tmp_path):
    blocked = tmp_path / "blocked"
    blocked.mkdir()
    os.chmod(blocked, 0o500)
    try:
        assert rt.atomic_write_json(blocked / "x.json", {"a": 1}) is False
        assert rt.append_jsonl(blocked / "x.jsonl", {"a": 1}) is False
    finally:
        os.chmod(blocked, 0o700)


# ---------------------------------------------------------------------------
# Retention
# ---------------------------------------------------------------------------

def _make_episode(episodes: Path, name: str, size: int = 100) -> Path:
    directory = episodes / name
    directory.mkdir()
    (directory / "meta.json").write_bytes(b"x" * size)
    return directory


def test_dir_size_bytes(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "f1").write_bytes(b"x" * 10)
    (tmp_path / "a" / "sub").mkdir()
    (tmp_path / "a" / "sub" / "f2").write_bytes(b"y" * 20)
    assert rt.dir_size_bytes(tmp_path / "a") == 30
    assert rt.dir_size_bytes(tmp_path / "missing") == 0


def test_prune_episodes_keep_last(tmp_path):
    episodes = tmp_path / "episodes"
    episodes.mkdir()
    names = [f"2026-10-{day:02d}T10-00-00" for day in range(1, 6)]
    for name in names:
        _make_episode(episodes, name)
    removed = rt.prune_episodes(episodes, keep_last=2, max_bytes=0)
    assert len(removed) == 3
    remaining = sorted(entry.name for entry in episodes.iterdir())
    assert remaining == names[-2:]
    assert all(path.parent == episodes for path in removed)


def test_prune_episodes_size_cap(tmp_path):
    episodes = tmp_path / "episodes"
    episodes.mkdir()
    names = [f"2026-10-{day:02d}T10-00-00" for day in range(1, 6)]
    for name in names:
        _make_episode(episodes, name, size=100)
    removed = rt.prune_episodes(episodes, keep_last=10, max_bytes=250)
    remaining = sorted(entry.name for entry in episodes.iterdir())
    assert remaining == names[-2:]      # newest 2 = 200 bytes <= 250, next would exceed
    assert len(removed) == 3


def test_prune_episodes_skips_files_and_symlinks(tmp_path):
    episodes = tmp_path / "episodes"
    episodes.mkdir()
    _make_episode(episodes, "2026-10-01T10-00-00")
    _make_episode(episodes, "2026-10-02T10-00-00")
    decoy_file = episodes / "notes.txt"
    decoy_file.write_text("keep me")
    target = tmp_path / "outside"
    target.mkdir()
    link = episodes / "2026-10-03T10-00-00"
    link.symlink_to(target, target_is_directory=True)
    rt.prune_episodes(episodes, keep_last=1, max_bytes=0)
    assert decoy_file.exists()
    assert link.is_symlink() and target.is_dir()


def test_prune_episodes_missing_dir(tmp_path):
    assert rt.prune_episodes(tmp_path / "missing") == []


def test_rotate_log_file(tmp_path):
    path = tmp_path / "agent.log"
    path.write_bytes(b"x" * 100)
    assert rt.rotate_log_file(path, max_bytes=50, keep=3) is True
    assert not path.exists()
    rot1 = path.with_name("agent.log.1")
    assert rot1.read_bytes() == b"x" * 100

    path.write_bytes(b"y" * 100)
    assert rt.rotate_log_file(path, max_bytes=50, keep=3) is True
    assert rot1.read_bytes() == b"y" * 100
    assert path.with_name("agent.log.2").read_bytes() == b"x" * 100

    path.write_bytes(b"small")
    assert rt.rotate_log_file(path, max_bytes=50, keep=3) is False
    assert rt.rotate_log_file(tmp_path / "missing.log") is False


def test_clean_tmp(tmp_path):
    tmp_dir = tmp_path / "tmp"
    tmp_dir.mkdir()
    old = tmp_dir / "old.txt"
    old.write_text("old")
    os.utime(old, (time.time() - 3600, time.time() - 3600))
    fresh = tmp_dir / "fresh.txt"
    fresh.write_text("fresh")
    subdir = tmp_dir / "sub"
    subdir.mkdir()
    assert rt.clean_tmp(tmp_path, max_age_s=60) == 1
    assert not old.exists()
    assert fresh.exists() and subdir.exists()
    assert rt.clean_tmp(tmp_path / "no-root") == 0


def test_iso_now():
    text = rt.iso_now()
    assert "T" in text and "+" in text or text.endswith("Z")
    deterministic = rt.iso_now(1_700_000_000.0)
    assert "T" in deterministic
    assert rt.iso_now(0.0).startswith("1970")
