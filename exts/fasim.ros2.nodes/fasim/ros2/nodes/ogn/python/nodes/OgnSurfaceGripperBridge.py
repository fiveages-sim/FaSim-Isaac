"""OmniGraph node: bridge USD IsaacSurfaceGripper prims to ROS 2 suction_controller topics."""

from __future__ import annotations

import atexit
import json
import re
import time
from typing import Any

_TOKEN_SPLIT_RE = re.compile(r"[^a-z0-9]+")
_STATUS_HEARTBEAT_S = 0.1
_MAX_SPIN_PER_TICK = 4


def normalize_namespace(namespace: str) -> str:
    """Normalize a ROS 2 namespace string (strip leading/trailing slashes)."""
    return (namespace or "").strip().strip("/")


def classify_suction_side(prim_path: str, root_path: str) -> str:
    """Classify an IsaacSurfaceGripper prim as ``left``, ``right``, or ``single``.

    Inspects path segments relative to ``root_path`` (or full path when not
    nested under ``root_path``) by splitting segment names on non-alphanumeric
    separators so ``Left_Arm``, ``Arm_Left``, ``M6_CCS_left``, ``left_suction``
    match ``left`` without matching substrings inside unrelated words.
    """
    norm_prim = (prim_path or "").rstrip("/")
    norm_root = (root_path or "").rstrip("/")
    if norm_root and (
        norm_prim == norm_root or norm_prim.startswith(norm_root + "/")
    ):
        rel = norm_prim[len(norm_root) :].lstrip("/")
    else:
        rel = norm_prim.lstrip("/")

    for segment in rel.split("/"):
        tokens = {tok for tok in _TOKEN_SPLIT_RE.split(segment.lower()) if tok}
        has_left = "left" in tokens
        has_right = "right" in tokens
        if has_left and not has_right:
            return "left"
        if has_right and not has_left:
            return "right"
    return "single"


def group_grippers_by_side(
    paths: list[str],
    root_path: str,
    left_name: str = "left_suction_controller",
    right_name: str = "right_suction_controller",
    single_name: str = "suction_controller",
) -> dict[str, list[str]]:
    """Group discovered IsaacSurfaceGripper paths by ROS controller prefix."""
    side_to_ctrl = {
        "left": (left_name or "left_suction_controller").strip().strip("/"),
        "right": (right_name or "right_suction_controller").strip().strip("/"),
        "single": (single_name or "suction_controller").strip().strip("/"),
    }
    grouped: dict[str, list[str]] = {}
    for path in sorted(set(paths)):
        side = classify_suction_side(path, root_path)
        ctrl = side_to_ctrl[side]
        grouped.setdefault(ctrl, []).append(path)
    return grouped


def controller_topic(controller_name: str, suffix: str) -> str:
    """Build a relative ROS topic ``<controller>/<suffix>`` for a namespaced node."""
    ctrl = (controller_name or "").strip().strip("/")
    sfx = (suffix or "").strip().lstrip("/")
    if not ctrl:
        return sfx
    return f"{ctrl}/{sfx}"


def _resolve_target_prim_path(db: Any) -> str:
    targets = db.inputs.targetPrim
    if not targets:
        return ""
    return str(targets[0]).rstrip("/")


class OgnSurfaceGripperBridgeInternalState:
    """Per-node-instance runtime state for SurfaceGripperBridge."""

    def __init__(self) -> None:
        self.initialized = False
        self.active = False
        self.groups: dict[str, list[str]] = {}
        self.pending_cmds: dict[str, int] = {}
        self.last_status: dict[str, tuple[bool, str]] = {}
        self.last_pub_time: dict[str, float] = {}
        self._context: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._subs: list[Any] = []
        self._pubs: dict[str, tuple[Any, Any]] = {}
        self._sg_iface: Any = None
        self._closed_status: Any = None
        self._timeline_sub: Any = None
        self._needs_reconfigure = False
        atexit.register(self.cleanup)

    def ensure_timeline_subscription(self) -> None:
        if self._timeline_sub is not None:
            return
        import carb
        import omni.timeline

        timeline = omni.timeline.get_timeline_interface()
        if timeline is None:
            carb.log_warn("SurfaceGripperBridge: omni.timeline unavailable")
            return
        stream = timeline.get_timeline_event_stream()
        if stream is None:
            carb.log_warn("SurfaceGripperBridge: timeline event stream unavailable")
            return
        self._timeline_sub = stream.create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP),
            self._on_stop,
        )

    def _on_stop(self, _event: Any) -> None:
        self.cleanup()
        self._needs_reconfigure = True

    def _discover_surface_grippers(self, root_path: str) -> list[str]:
        import omni.usd
        from pxr import Usd

        stage = omni.usd.get_context().get_stage()
        if stage is None or not root_path:
            return []
        root = stage.GetPrimAtPath(root_path)
        if not root or not root.IsValid():
            return []
        found: list[str] = []
        for prim in Usd.PrimRange(root):
            if prim.GetTypeName() == "IsaacSurfaceGripper" and prim.IsActive():
                found.append(str(prim.GetPath()))
        return sorted(found)

    def setup(
        self,
        *,
        root_path: str,
        namespace: str,
        left_name: str,
        right_name: str,
        single_name: str,
        publish_status: bool,
    ) -> list[str]:
        import carb

        self.cleanup()
        paths = self._discover_surface_grippers(root_path)
        if not paths:
            self.initialized = True
            self.active = False
            carb.log_info(
                f"SurfaceGripperBridge: no active IsaacSurfaceGripper under {root_path!r}; idle"
            )
            return []

        import rclpy
        from isaacsim.robot.surface_gripper.bindings._surface_gripper import (
            GripperStatus,
            acquire_surface_gripper_interface,
        )
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Bool, Int32, String

        sg_iface = acquire_surface_gripper_interface()
        sg_iface.set_write_to_usd(True)

        groups = group_grippers_by_side(
            paths,
            root_path,
            left_name=left_name,
            right_name=right_name,
            single_name=single_name,
        )

        ns = normalize_namespace(namespace)
        context = rclpy.Context()
        rclpy.init(context=context, args=None)
        node = rclpy.create_node(
            "fasim_surface_gripper_bridge",
            context=context,
            namespace=ns or "",
        )
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        subs: list[Any] = []
        pubs: dict[str, tuple[Any, Any]] = {}
        for ctrl_name in sorted(groups):
            cmd_topic = controller_topic(ctrl_name, "target_command")

            def _make_cb(name: str):
                def _cb(msg: Int32) -> None:
                    val = int(msg.data)
                    if val not in (0, 1):
                        carb.log_warn(
                            f"SurfaceGripperBridge: ignoring invalid target_command={val} on {name}"
                        )
                        return
                    self.pending_cmds[name] = val

                return _cb

            subs.append(node.create_subscription(Int32, cmd_topic, _make_cb(ctrl_name), 10))
            if publish_status:
                pub_gripped = node.create_publisher(
                    Bool, controller_topic(ctrl_name, "is_gripped"), 10
                )
                pub_objs = node.create_publisher(
                    String, controller_topic(ctrl_name, "gripped_objects"), 10
                )
                pubs[ctrl_name] = (pub_gripped, pub_objs)

        self._sg_iface = sg_iface
        self._closed_status = GripperStatus.Closed
        self._context = context
        self._node = node
        self._executor = executor
        self._subs = subs
        self._pubs = pubs
        self.groups = groups
        self.pending_cmds = {}
        self.last_status = {}
        self.last_pub_time = {}
        self.initialized = True
        self.active = True

        carb.log_info(
            "SurfaceGripperBridge: active "
            + json.dumps({"namespace": ns, "groups": groups}, ensure_ascii=False)
        )
        return paths

    def step(self, publish_status: bool) -> None:
        if not self.active or self._executor is None or self._sg_iface is None:
            return

        for _ in range(_MAX_SPIN_PER_TICK):
            self._executor.spin_once(timeout_sec=0.0)

        if self.pending_cmds:
            cmds = dict(self.pending_cmds)
            self.pending_cmds.clear()
            for ctrl_name, cmd in cmds.items():
                for path in self.groups.get(ctrl_name, ()):
                    if cmd == 0:
                        self._sg_iface.close_gripper(path)
                    elif cmd == 1:
                        self._sg_iface.open_gripper(path)

        if not publish_status or not self._pubs:
            return

        from std_msgs.msg import Bool, String

        now = time.monotonic()
        for ctrl_name, (pub_gripped, pub_objs) in self._pubs.items():
            gripped_any = False
            objs_all: set[str] = set()
            for path in self.groups.get(ctrl_name, ()):
                st = self._sg_iface.get_gripper_status(path)
                objs = self._sg_iface.get_gripped_objects(path) or []
                for obj in objs:
                    objs_all.add(str(obj))
                if st == self._closed_status and objs:
                    gripped_any = True

            objs_json = json.dumps(sorted(objs_all), ensure_ascii=False)
            state_tuple = (gripped_any, objs_json)
            prev = self.last_status.get(ctrl_name)
            last_t = self.last_pub_time.get(ctrl_name, 0.0)
            if prev != state_tuple or (now - last_t) >= _STATUS_HEARTBEAT_S:
                bmsg = Bool()
                bmsg.data = gripped_any
                pub_gripped.publish(bmsg)

                smsg = String()
                smsg.data = objs_json
                pub_objs.publish(smsg)

                self.last_status[ctrl_name] = state_tuple
                self.last_pub_time[ctrl_name] = now

    def cleanup(self) -> None:
        if self._sg_iface is not None and self.groups:
            for paths in self.groups.values():
                for path in paths:
                    try:
                        self._sg_iface.open_gripper(path)
                    except Exception:
                        pass

        node = self._node
        executor = self._executor
        context = self._context
        subs = self._subs
        pubs = self._pubs

        self._subs = []
        self._pubs = {}
        self._node = None
        self._executor = None
        self._context = None
        self._sg_iface = None
        self._closed_status = None
        self.groups = {}
        self.pending_cmds = {}
        self.last_status = {}
        self.last_pub_time = {}
        self.initialized = False
        self.active = False

        if node is not None:
            for sub in subs:
                try:
                    node.destroy_subscription(sub)
                except Exception:
                    pass
            for pub_gripped, pub_objs in pubs.values():
                try:
                    node.destroy_publisher(pub_gripped)
                except Exception:
                    pass
                try:
                    node.destroy_publisher(pub_objs)
                except Exception:
                    pass
            if executor is not None:
                try:
                    executor.remove_node(node)
                except Exception:
                    pass
            try:
                node.destroy_node()
            except Exception:
                pass

        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass

        if context is not None:
            try:
                if context.ok():
                    import rclpy

                    rclpy.shutdown(context=context)
            except Exception:
                pass


class OgnSurfaceGripperBridge:
    @staticmethod
    def internal_state() -> OgnSurfaceGripperBridgeInternalState:
        return OgnSurfaceGripperBridgeInternalState()

    @staticmethod
    def release(node: Any) -> None:
        try:
            from fasim.ros2.nodes.ogn.python.nodes.OgnSurfaceGripperBridgeDatabase import (
                OgnSurfaceGripperBridgeDatabase,
            )

            state = OgnSurfaceGripperBridgeDatabase.per_instance_state(node)
        except Exception:
            state = None
        if state is not None:
            state.cleanup()
            state._timeline_sub = None

    @staticmethod
    def compute(db: Any) -> bool:
        import carb
        import omni.graph.core as og

        state = db.per_instance_state
        state.ensure_timeline_subscription()

        if state._needs_reconfigure:
            db.state.configured = False
            state._needs_reconfigure = False

        if not bool(db.inputs.enabled):
            if state.initialized or state.active:
                state.cleanup()
            db.state.configured = True
            db.outputs.discoveredGrippers = ""
            db.outputs.execOut = og.ExecutionAttributeState.ENABLED
            return True

        if not db.state.configured or not state.initialized:
            root_path = _resolve_target_prim_path(db)
            if not root_path:
                carb.log_warn("SurfaceGripperBridge: inputs:targetPrim is empty")
                db.outputs.discoveredGrippers = ""
                return False
            try:
                paths = state.setup(
                    root_path=root_path,
                    namespace=str(db.inputs.namespace or ""),
                    left_name=str(db.inputs.leftControllerName or ""),
                    right_name=str(db.inputs.rightControllerName or ""),
                    single_name=str(db.inputs.singleControllerName or ""),
                    publish_status=bool(db.inputs.publishStatus),
                )
            except Exception as exc:
                carb.log_error(f"SurfaceGripperBridge setup failed: {exc}")
                state.cleanup()
                db.outputs.discoveredGrippers = ""
                return False
            db.outputs.discoveredGrippers = ",".join(paths)
            db.state.configured = True

        if state.active:
            try:
                state.step(bool(db.inputs.publishStatus))
            except Exception as exc:
                carb.log_error(f"SurfaceGripperBridge step failed: {exc}")
                return False

        db.outputs.execOut = og.ExecutionAttributeState.ENABLED
        return True
