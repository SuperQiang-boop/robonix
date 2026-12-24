#!/usr/bin/env python3
"""Split the launcher's allowed physical cores between Scene and lidar processing."""

import os
from pathlib import Path
import sys


def cpuset(role):
    cores = {}
    for cpu in sorted(os.sched_getaffinity(0)):
        siblings = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list")
        try:
            key = siblings.read_text().strip()
        except OSError:
            return ""
        cores.setdefault(key, []).append(cpu)
    if len(cores) < 4:
        return ""
    groups = list(cores.values())
    selected = groups[-2:] if role == "scene" else groups[:-2]
    return ",".join(map(str, sorted(cpu for group in selected for cpu in group)))


if __name__ == "__main__":
    role = sys.argv[1]
    if role not in ("scene", "lidar"):
        raise SystemExit("expected scene or lidar")
    cpus = cpuset(role)
    if cpus:
        print(f"[{role}] CPUs {cpus}", file=sys.stderr)
    else:
        print(f"[{role}] fewer than four known physical cores, skipping CPU affinity", file=sys.stderr)
    print(cpus)
