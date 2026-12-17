#!/usr/bin/env python3
"""Read-only filesystem/Git inventory; does not source configs or start ROS/Isaac."""
import argparse
import os
from pathlib import Path
import subprocess


def command(argv):
    env = dict(os.environ, GIT_OPTIONAL_LOCKS="0", GIT_TERMINAL_PROMPT="0")
    try:
        result = subprocess.run(argv, text=True, capture_output=True, env=env, timeout=30)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return f"[unavailable] {exc}"
    output = (result.stdout + result.stderr).strip()
    return output if result.returncode == 0 else f"[exit {result.returncode}] {output}"


def repo(path):
    print(f"\n## Repository: {path}")
    if not (path / ".git").exists():
        print("[missing] Git checkout; an empty submodule directory is not initialized.")
        return
    base = ["git", "-c", "core.fsmonitor=false", "-C", str(path)]
    for label, args in [
        ("branch", ["branch", "--show-current"]),
        ("HEAD", ["rev-parse", "HEAD"]),
        ("status", ["status", "--short"]),
        ("submodules (+ differs from gitlink; - uninitialized; U conflicted)",
         ["submodule", "status", "--recursive"]),
    ]:
        print(f"{label}:\n{command(base + args) or '(empty)'}")


def config_lines(path, keys):
    print(f"\n## Config: {path}")
    if not path.is_file():
        print("[missing] optional/local file; inspect repository defaults")
        return
    # Print only relevant configuration keys, never the whole environment or secrets.
    for line in path.read_text(encoding="utf-8").splitlines():
        clean = line.strip()
        if clean and not clean.startswith("#") and "=" in clean:
            key = clean.split("=", 1)[0].strip()
            if key in keys:
                print(clean)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fasim", type=Path, required=True)
    parser.add_argument("--lerobot", type=Path, required=True)
    parser.add_argument("--ros-ws", type=Path, required=True)
    parser.add_argument("--isaacsim", type=Path, required=True)
    args = parser.parse_args()
    fasim, lerobot, ros, isaac = (
        p.expanduser().resolve() for p in (args.fasim, args.lerobot, args.ros_ws, args.isaacsim)
    )
    print("Static inventory only. Missing items are findings, not runtime test results.")
    for path in (fasim, lerobot, ros):
        repo(path)
    version = isaac / "VERSION"
    print(f"\n## Isaac: {isaac}\nVERSION: " +
          (version.read_text().strip() if version.is_file() else "[missing]"))
    for name in ("fasim.steering.nodes", "fasim.ros2.nodes", "fasim.replicator.sdg"):
        target = isaac / "extsUser" / name
        print(f"{name}: {target.resolve()} [{'present' if target.is_dir() else 'missing'}]")
    print("Extension paths do not prove Kit enabled them; verify startup logs separately.")
    keys = {"ISAACSIM_DIR", "RUN_PHYSICS_BACKEND", "RUN_KIT_PROFILE",
            "RUN_ROS2_WS", "RUN_ISAAC_ROS_WS", "RUN_SET_CPU_PERFORMANCE"}
    for file in ("fa_sim.conf", "fa_sim.local.conf"):
        config_lines(fasim / "config" / file, keys)
    for file in (".fa-env.toml", ".fa-env.local.toml"):
        config_lines(lerobot / file, {"backend", "venv", "train_venv", "workspace", "version"})
    for path in (ros / "install/setup.bash", fasim / "isaac_jazzy_ws/install/setup.bash",
                 lerobot / ".venv/bin/python", lerobot / ".venv/bin/motion-generation"):
        print(f"{'[present]' if path.is_file() else '[missing]'} {path}")
    if (lerobot / "submodules/lerobot").exists():
        print("[review] submodules/lerobot exists; check .gitmodules and actual import origin before reuse.")
    print("\nNext: source the selected workspace in a separate shell; check package prefixes, "
          "xacro output and running controllers as described in references/environment.md.")


if __name__ == "__main__":
    main()
