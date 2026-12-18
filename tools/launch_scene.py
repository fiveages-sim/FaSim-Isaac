#!/usr/bin/env python3
"""Standalone Isaac Sim Python scene runner for FaSim-Isaac.

Loads a USD/USDA scene inside SimulationApp, enables ROS 2 / FaSim extensions,
starts timeline playback (unless --no-autoplay), and cleanly stops timeline +
ROS 2 / Nav2 subprocesses on SIGINT / SIGTERM.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path
from typing import Any


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run a USD scene in Isaac Sim SimulationApp")
    parser.add_argument("--usd", required=True, help="Path to USD/USDA scene file")
    parser.add_argument("--headless", action="store_true", help="Run without GUI window")
    parser.add_argument(
        "--window-width",
        type=int,
        default=1280,
        help="GUI window and viewport width in pixels",
    )
    parser.add_argument(
        "--window-height",
        type=int,
        default=720,
        help="GUI window and viewport height in pixels",
    )
    parser.add_argument(
        "--show-ui",
        action="store_true",
        help="Keep editor UI panels visible instead of defaulting to F7 viewport-only mode",
    )
    parser.add_argument(
        "--physics",
        choices=("physx", "newton"),
        default="physx",
        help="Physics backend",
    )
    parser.add_argument(
        "--experience",
        default=None,
        help="Optional explicit .kit experience file override",
    )
    parser.add_argument(
        "--ext-folder",
        action="append",
        default=[],
        help="Additional Kit extension folder (repeatable)",
    )
    parser.add_argument(
        "--kit-arg",
        action="append",
        default=[],
        help="Extra Carb/Kit CLI argument (repeatable)",
    )
    parser.add_argument(
        "--ready-file",
        default=None,
        help="Atomic JSON status file written once stage is loaded and playing",
    )
    parser.add_argument(
        "--no-autoplay",
        action="store_true",
        help="Open stage without calling timeline.play()",
    )
    parser.add_argument(
        "--stop-settle-frames",
        type=int,
        default=25,
        help="Frames to pump after timeline.stop() during shutdown",
    )
    args, _unknown = parser.parse_known_args(argv)
    return args


def _write_ready_file(ready_path: Path | None, payload: dict[str, Any]) -> None:
    if ready_path is None:
        return
    ready_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = ready_path.with_name(f".{ready_path.name}.tmp.{os.getpid()}")
    tmp_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp_path, ready_path)


def _enable_extensions(ext_manager: Any, required: list[str], optional: list[str]) -> None:
    for ext_id in required:
        ok = ext_manager.set_extension_enabled_immediate(ext_id, True)
        if not ok or not ext_manager.is_extension_enabled(ext_id):
            raise RuntimeError(f"Failed to enable required Kit extension: {ext_id}")
    for ext_id in optional:
        try:
            ok = ext_manager.set_extension_enabled_immediate(ext_id, True)
            if not ok or not ext_manager.is_extension_enabled(ext_id):
                print(
                    f"[FaSim] WARN: optional extension could not be enabled: {ext_id}",
                    flush=True,
                )
        except Exception as exc:
            print(
                f"[FaSim] WARN: optional extension '{ext_id}' failed: {exc}",
                flush=True,
            )


def main() -> int:
    args = _parse_args()
    usd_path = Path(args.usd).expanduser().resolve()
    if not usd_path.is_file():
        print(f"[FaSim] ERROR: USD scene not found: {usd_path}", file=sys.stderr, flush=True)
        return 2

    ready_path = Path(args.ready_file).expanduser().resolve() if args.ready_file else None
    repo_root = Path(__file__).resolve().parents[1]

    experience = ""
    if args.experience:
        experience = str(Path(args.experience).expanduser().resolve())
    elif args.physics == "newton":
        newton_kit = repo_root / "config" / "fasim.python.newton.kit"
        if newton_kit.is_file():
            experience = str(newton_kit)

    extra_args: list[str] = [
        "--/exts/isaacsim.ros2.bridge/ros_distro=system_default",
        "--/app/omni.graph.scriptnode/opt_in=true",
        "--/app/scripting/ignoreWarningDialog=true",
        "--/app/player/useFixedTimeStepping=true",
        "--/app/runLoops/main/rateLimitEnabled=true",
        "--/app/runLoops/main/manualModeEnabled=true",
        "--/app/useFabricSceneDelegate=true",
    ]
    if not args.headless and not args.show_ui:
        extra_args.append("--/persistent/app/viewport/noPadding=true")
    isaac_path = os.environ.get("ISAAC_PATH", "").strip()
    if isaac_path:
        for sub in ("extscache", "extsUser", "extsDeprecated"):
            cand = Path(isaac_path) / sub
            if cand.is_dir():
                extra_args.extend(["--ext-folder", str(cand)])
    for folder in args.ext_folder:
        resolved = Path(folder).expanduser().resolve()
        extra_args.extend(["--ext-folder", str(resolved)])
    for kit_arg in args.kit_arg:
        extra_args.append(kit_arg)

    from isaacsim import SimulationApp

    launch_config: dict[str, Any] = {
        "headless": bool(args.headless),
        "width": int(args.window_width),
        "height": int(args.window_height),
        "window_width": int(args.window_width),
        "window_height": int(args.window_height),
        "create_new_stage": False,
        "open_usd": None,
        "sync_loads": True,
        "fast_shutdown": True,
        "extra_args": extra_args,
    }
    simulation_app = SimulationApp(launch_config, experience=experience)

    stop_state = {"requested": False, "count": 0}

    def _on_signal(signum: int, _frame: Any) -> None:
        stop_state["count"] += 1
        stop_state["requested"] = True
        if stop_state["count"] >= 2:
            raise KeyboardInterrupt(f"Forced interrupt on repeated signal {signum}")

    # SimulationApp.__init__ installs its own hard-exit SIGINT handler; override both
    # SIGINT and SIGTERM so timeline.stop() always runs before shutdown.
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    timeline = None
    exit_code = 0
    try:
        import omni.kit.app
        import omni.timeline
        import omni.usd

        ext_manager = omni.kit.app.get_app().get_extension_manager()
        optional_exts = [
            "fasim.steering.nodes",
            "omni.physics.isaacsimready",
            "fasim.replicator.sdg",
        ]
        if not args.headless:
            optional_exts.append("omni.kit.ui.actions")
        _enable_extensions(
            ext_manager,
            required=[
                "isaacsim.ros2.bridge",
                "isaacsim.ros2.sim_control",
                "fasim.ros2.nodes",
            ],
            optional=optional_exts,
        )

        if args.physics == "newton":
            try:
                from fasim.ros2.nodes.scripts.extension import _configure_newton_mjwarp_limits

                _configure_newton_mjwarp_limits()
            except Exception as exc:
                print(
                    f"[FaSim] WARN: failed to configure Newton MJWarp limits: {exc}",
                    flush=True,
                )

        try:
            from omni.physics.isaacsimready import get_variant_switcher

            switcher = get_variant_switcher()
            if switcher is not None:
                switcher.register_simulator_variant("PhysX", "physx")
                switcher.register_simulator_variant("Newton", "mujoco")
        except Exception as exc:
            print(f"[FaSim] WARN: could not register VariantSwitcher mappings: {exc}", flush=True)

        for _ in range(5):
            if stop_state["requested"]:
                break
            simulation_app.update()

        if not stop_state["requested"]:
            usd_ctx = omni.usd.get_context()
            print(f"[FaSim] opening stage: {usd_path}", flush=True)
            if not usd_ctx.open_stage(str(usd_path)):
                raise RuntimeError(f"Failed to open USD stage: {usd_path}")

            stage_deadline = time.monotonic() + 120.0
            while not stop_state["requested"]:
                simulation_app.update()
                state = usd_ctx.get_stage_state()
                _, _, files_loading = usd_ctx.get_stage_loading_status()
                if state == omni.usd.StageState.OPENED and files_loading == 0:
                    break
                if time.monotonic() >= stage_deadline:
                    raise TimeoutError(f"Timed out loading USD stage: {usd_path}")

            for _ in range(10):
                if stop_state["requested"]:
                    break
                simulation_app.update()

            while not stop_state["requested"]:
                _, _, files_loading = usd_ctx.get_stage_loading_status()
                if files_loading == 0:
                    break
                if time.monotonic() >= stage_deadline:
                    raise TimeoutError(f"Timed out finishing USD stage settle: {usd_path}")
                simulation_app.update()

            if usd_ctx.get_stage() is None:
                raise RuntimeError(f"USD stage is None after open_stage: {usd_path}")

        if not stop_state["requested"]:
            if not args.headless and not args.show_ui:
                try:
                    import carb
                    import omni.kit.actions.core as actions_core

                    action = actions_core.get_action_registry().get_action(
                        "omni.kit.ui.actions", "toggle_ui"
                    )
                    if action is not None:
                        action.execute(True)
                    else:
                        carb.settings.get_settings().set("/app/window/hideUi", True)
                    for _ in range(3):
                        if stop_state["requested"]:
                            break
                        simulation_app.update()
                except Exception as exc:
                    print(
                        f"[FaSim] WARN: failed to enter F7 viewport-only mode: {exc}",
                        flush=True,
                    )

            timeline = omni.timeline.get_timeline_interface()
            if not args.no_autoplay:
                print("[FaSim] starting timeline playback...", flush=True)
                timeline.play()
                for _ in range(5):
                    if stop_state["requested"]:
                        break
                    simulation_app.update()

            hide_ui_val = bool(args.headless)
            try:
                import carb

                hide_ui_val = bool(carb.settings.get_settings().get("/app/window/hideUi"))
            except Exception:
                pass

            sdg_sock_str = ""
            try:
                if ext_manager.is_extension_enabled("fasim.replicator.sdg"):
                    from fasim.replicator.sdg import runtime as _sdg_runtime

                    sdg_sock_str = str(_sdg_runtime.socket_path())
            except Exception:
                pass

            _write_ready_file(
                ready_path,
                {
                    "status": "loaded" if args.no_autoplay else "playing",
                    "pid": os.getpid(),
                    "usd": str(usd_path),
                    "headless": bool(args.headless),
                    "physics": args.physics,
                    "hide_ui": hide_ui_val,
                    "window_size": [int(args.window_width), int(args.window_height)],
                    "sdg_socket": sdg_sock_str,
                },
            )
            print("[FaSim] scene ready.", flush=True)

            while not stop_state["requested"] and simulation_app.is_running():
                simulation_app.update()
    except Exception as exc:
        exit_code = 1
        print(f"[FaSim] ERROR: {exc}", file=sys.stderr, flush=True)
        try:
            _write_ready_file(
                ready_path,
                {
                    "status": "error",
                    "pid": os.getpid(),
                    "usd": str(usd_path),
                    "error": str(exc),
                },
            )
        except Exception:
            pass
    finally:
        if timeline is not None:
            try:
                if timeline.is_playing():
                    print("[FaSim] stopping timeline for ROS2/Nav2 teardown...", flush=True)
                    timeline.stop()
                    settle_frames = max(1, int(args.stop_settle_frames))
                    settle_start = time.monotonic()
                    frames_done = 0
                    while frames_done < settle_frames or (time.monotonic() - settle_start) < 0.5:
                        if (time.monotonic() - settle_start) >= 3.0:
                            break
                        simulation_app.update()
                        frames_done += 1
            except Exception as exc:
                print(f"[FaSim] WARN: error stopping timeline: {exc}", flush=True)

        import threading

        reap_deadline = time.monotonic() + 8.0
        for t in list(threading.enumerate()):
            if t is threading.current_thread() or not t.is_alive():
                continue
            if t.name.startswith("fasim_"):
                rem = reap_deadline - time.monotonic()
                if rem > 0:
                    t.join(timeout=rem)

        if ready_path is not None:
            try:
                ready_path.unlink(missing_ok=True)
            except Exception:
                pass

        print("[FaSim] closing SimulationApp...", flush=True)
        simulation_app.close()

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
