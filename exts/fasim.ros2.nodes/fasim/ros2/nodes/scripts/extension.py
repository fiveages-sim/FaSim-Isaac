import asyncio
import os

import carb
import omni.ext
import omni.kit.app

from fasim.ros2.nodes.library_path import ensure_isaac_ros2_library_path


def _configure_newton_mjwarp_limits() -> None:
    """Raise default Newton MJWarp contact/constraint limits when Newton is active."""
    ext_manager = omni.kit.app.get_app().get_extension_manager()
    if not ext_manager.is_extension_enabled("isaacsim.physics.newton"):
        return

    try:
        import isaacsim.physics.newton.impl.extension as newton_ext
        from isaacsim.physics.newton.impl.newton_config import NewtonConfig
        from isaacsim.physics.newton.impl.solver_config import MuJoCoSolverConfig
    except Exception as exc:
        carb.log_warn(f"[fasim.ros2.nodes] Failed to import Newton config types: {exc}")
        return

    settings = carb.settings.get_settings()
    target_nconmax = int(settings.get("/exts/fasim.ros2.nodes/newton_nconmax") or 2048)
    target_njmax = int(settings.get("/exts/fasim.ros2.nodes/newton_njmax") or 8192)

    cfg = newton_ext.get_newton_config() or NewtonConfig()
    solver_cfg = getattr(cfg, "solver_cfg", None)
    solver_type = getattr(solver_cfg, "solver_type", None)
    if solver_type not in (None, "None", "", "mujoco"):
        return

    if not isinstance(solver_cfg, MuJoCoSolverConfig):
        cfg.solver_cfg = MuJoCoSolverConfig(nconmax=target_nconmax, njmax=target_njmax)
        changed = True
    else:
        cur_nconmax = int(solver_cfg.nconmax or 0)
        cur_njmax = int(solver_cfg.njmax or 0)
        new_nconmax = max(cur_nconmax, target_nconmax)
        new_njmax = max(cur_njmax, target_njmax)
        changed = (new_nconmax != cur_nconmax) or (new_njmax != cur_njmax)
        solver_cfg.nconmax = new_nconmax
        solver_cfg.njmax = new_njmax

    if changed:
        newton_ext.configure_newton(cfg)
        msg = (
            f"[fasim.ros2.nodes] Configured Newton MJWarp limits: "
            f"nconmax={cfg.solver_cfg.nconmax}, njmax={cfg.solver_cfg.njmax}"
        )
        carb.log_info(msg)
        print(msg, flush=True)


async def _open_startup_usd(usd_path: str, *, autoplay: bool = False) -> None:
    """Open ``usd_path`` once full Isaac Sim finishes app startup + initial new stage."""
    try:
        import omni.timeline
        import omni.usd

        app = omni.kit.app.get_app()
        for _ in range(600):
            if app.is_app_ready():
                break
            await app.next_update_async()
        for _ in range(3):
            await app.next_update_async()

        if not os.path.isfile(usd_path):
            carb.log_error(f"[fasim.ros2.nodes] Startup USD not found: {usd_path}")
            return

        msg = f"[fasim.ros2.nodes] Opening startup USD: {usd_path}"
        carb.log_info(msg)
        print(msg, flush=True)
        ok, err = await omni.usd.get_context().open_stage_async(usd_path)
        if not ok:
            carb.log_error(f"[fasim.ros2.nodes] Failed to open startup USD {usd_path}: {err}")
            return

        if autoplay:
            for _ in range(5):
                await app.next_update_async()
            omni.timeline.get_timeline_interface().play()
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        carb.log_error(f"[fasim.ros2.nodes] _open_startup_usd error: {exc}")


class PublicExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._startup_usd_task = None
        # OmniGraph scans this extension for .ogn files when the module loads.
        ensure_isaac_ros2_library_path()
        _configure_newton_mjwarp_limits()

        settings = carb.settings.get_settings()
        startup_usd = os.environ.get("FASIM_STARTUP_USD", "").strip()
        if not startup_usd:
            startup_usd = str(settings.get("/exts/fasim.ros2.nodes/startup_usd") or "").strip()
        raw_autoplay = os.environ.get("FASIM_STARTUP_AUTOPLAY", "").strip().lower()
        autoplay = (
            raw_autoplay in ("1", "true", "yes", "on")
            if raw_autoplay
            else bool(settings.get("/exts/fasim.ros2.nodes/startup_autoplay"))
        )
        if startup_usd:
            self._startup_usd_task = asyncio.ensure_future(
                _open_startup_usd(startup_usd, autoplay=autoplay)
            )
        return

    def on_shutdown(self):
        task = getattr(self, "_startup_usd_task", None)
        if task is not None and not task.done():
            task.cancel()
        self._startup_usd_task = None
        return
