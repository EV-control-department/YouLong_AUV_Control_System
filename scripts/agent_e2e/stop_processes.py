"""Stop owned Linux processes, including ROS nodes in detached sessions.

Normal shutdown uses a unique inherited run token. Explicit stop/restart also
supports old untagged processes, restricted to this repository and ROS domain.
No environment values or command lines are printed.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class Process:
    pid: int
    start: str
    ppid: int
    state: str
    args: tuple[str, ...]
    cwd: str
    token: str
    domain: str


def inspect_process(pid: int) -> Process | None:
    try:
        root = Path('/proc') / str(pid)
        fields = (root / 'stat').read_text().rsplit(')', 1)[1].split()
        args = tuple(v.decode(errors='replace') for v in
                     (root / 'cmdline').read_bytes().split(b'\0') if v)
        env = {}
        for value in (root / 'environ').read_bytes().split(b'\0'):
            key, sep, data = value.partition(b'=')
            if sep and key in (b'YOULONG_RUN_ID', b'ROS_DOMAIN_ID'):
                env[key] = data.decode(errors='replace')
        return Process(pid, fields[19], int(fields[1]), fields[0], args,
                       str((root / 'cwd').resolve()),
                       env.get(b'YOULONG_RUN_ID', ''), env.get(b'ROS_DOMAIN_ID', ''))
    except (OSError, ValueError, IndexError):
        return None


def inventory() -> dict[int, Process]:
    found = {}
    for path in Path('/proc').glob('[0-9]*'):
        process = inspect_process(int(path.name))
        if process is not None:
            found[process.pid] = process
    return found


def ancestors(processes: dict[int, Process]) -> set[int]:
    excluded = {os.getpid()}
    pid = os.getppid()
    while pid > 0 and pid not in excluded:
        excluded.add(pid)
        process = processes.get(pid)
        if process is None:
            break
        pid = process.ppid
    return excluded


def legacy_match(process: Process, repo: str, domain: str) -> bool:
    if process.domain != domain:
        return False
    args = process.args
    if (len(args) > 4 and args[1].endswith('/ros2') and args[2] == 'launch'
            and args[3] in ('uv_agent', 'uv_sim_bringup') and process.cwd == repo):
        return True
    if len(args) > 1 and args[1] == repo + '/visualization/agent_dashboard.py':
        return True
    # ROS launch creates separate sessions for installed node executables.
    # These may outlive the launch parent and change their working directory.
    prefixes = (repo + '/workspace_auv/install/', repo + '/workspace_sim/install/')
    return any(arg.startswith(prefixes) for arg in args[:2])


def select_targets(processes, *, token=None, repo=None, domain=None):
    excluded = ancestors(processes)
    selected = {pid: p for pid, p in processes.items()
                if pid not in excluded and p.state != 'Z' and
                ((token is not None and p.token == token) or
                 (domain is not None and legacy_match(p, repo, domain)))}
    # Include descendants even if a child sanitizes its environment or changes
    # sessions. Snapshot them before signalling any parent.
    while True:
        children = {pid: p for pid, p in processes.items()
                    if pid not in excluded and pid not in selected
                    and p.state != 'Z' and p.ppid in selected}
        if not children:
            return selected
        selected.update(children)


def alive(process: Process) -> bool:
    current = inspect_process(process.pid)
    return bool(current and current.start == process.start and current.state != 'Z')


def stop(*, token=None, repo=None, domain=None, grace=5.0, terminate_grace=2.0):
    tracked = select_targets(inventory(), token=token, repo=repo, domain=domain)
    for sig, timeout in ((signal.SIGINT, grace), (signal.SIGTERM, terminate_grace),
                         (signal.SIGKILL, 2.0)):
        # Catch newly created children while parents are shutting down. Tokens
        # also find descendants whose parent already exited or called setsid().
        tracked.update(select_targets(inventory(), token=token, repo=repo, domain=domain))
        for process in list(tracked.values()):
            if alive(process):
                try:
                    os.kill(process.pid, sig)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + timeout
        while any(alive(p) for p in tracked.values()) and time.monotonic() < deadline:
            time.sleep(.05)
    remaining = [p.pid for p in tracked.values() if alive(p)]
    return len(tracked), remaining


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--token')
    mode.add_argument('--domain')
    parser.add_argument('--repo', type=Path)
    args = parser.parse_args()
    if args.token == '' or (args.domain is not None and args.repo is None):
        parser.error('a non-empty token, or --domain together with --repo, is required')
    # A second Ctrl+C must not interrupt the cleanup half way through.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    count, remaining = stop(token=args.token,
                            repo=str(args.repo.resolve()) if args.repo else None,
                            domain=args.domain)
    if remaining:
        print(f'仍有进程未退出，PID: {remaining}', flush=True)
        return 1
    print(f'清理完成：{count} 个所属进程已退出。', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
