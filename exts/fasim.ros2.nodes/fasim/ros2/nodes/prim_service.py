"""Process-level singleton ROS 2 services for querying and mutating USD prims.

Exposes the four ``isaac_ros2_messages`` services at global root scope:
- ``/get_prims``
- ``/get_prim_attributes``
- ``/get_prim_attribute``
- ``/set_prim_attribute``

This keeps stage-wide USD queries out of per-robot OmniGraph payloads so
single-robot and multi-robot scenes never miss or duplicate the servers.
"""

from __future__ import annotations

import asyncio
import json
import os
import threading
from typing import Any

_SERVICE_CALL_TIMEOUT_S = 10.0

_SCALAR_CONVERTERS: dict[str, Any] = {
    "bool": bool,
    "int": int,
    "int64": int,
    "uint": int,
    "uint64": int,
    "uchar": int,
    "float": float,
    "double": float,
    "half": float,
    "string": str,
    "token": str,
}

_QUAT_TYPES = ("quatd", "quatf", "quath")
_VEC2_FLOAT_TYPES = ("double2", "float2", "half2", "texCoord2d", "texCoord2f", "texCoord2h")
_VEC3_FLOAT_TYPES = (
    "double3",
    "float3",
    "half3",
    "point3d",
    "point3f",
    "point3h",
    "normal3d",
    "normal3f",
    "normal3h",
    "vector3d",
    "vector3f",
    "vector3h",
    "color3d",
    "color3f",
    "color3h",
    "texCoord3d",
    "texCoord3f",
    "texCoord3h",
)
_VEC4_FLOAT_TYPES = ("double4", "float4", "half4", "color4d", "color4f", "color4h")


def _build_vec_spec() -> dict[str, tuple[str, int, Any]]:
    """Map USD vector/role type names to (Gf attr name, expected length, elem cast)."""
    specs: dict[str, tuple[str, int, Any]] = {"int2": ("Vec2i", 2, int), "int3": ("Vec3i", 3, int), "int4": ("Vec4i", 4, int)}
    for name in _VEC2_FLOAT_TYPES:
        gf_cls = "Vec2d" if name.endswith("d") else ("Vec2h" if name.endswith("h") else "Vec2f")
        specs[name] = (gf_cls, 2, float)
    for name in _VEC3_FLOAT_TYPES:
        gf_cls = "Vec3d" if name.endswith("d") else ("Vec3h" if name.endswith("h") else "Vec3f")
        specs[name] = (gf_cls, 3, float)
    for name in _VEC4_FLOAT_TYPES:
        gf_cls = "Vec4d" if name.endswith("d") else ("Vec4h" if name.endswith("h") else "Vec4f")
        specs[name] = (gf_cls, 4, float)
    return specs


_VEC_SPECS = _build_vec_spec()
_MATRIX_SPECS: dict[str, tuple[str, int]] = {
    "matrix2d": ("Matrix2d", 2),
    "matrix3d": ("Matrix3d", 3),
    "matrix4d": ("Matrix4d", 4),
}


def _to_jsonable(value: Any) -> Any:
    """Convert a USD/Gf/Vt Python value into a JSON-serializable object."""
    if value is None or isinstance(value, bool):
        return value
    if isinstance(value, int):
        return int(value)
    if isinstance(value, float):
        return float(value)
    if isinstance(value, str):
        return value
    if hasattr(value, "path") and hasattr(value, "resolvedPath"):
        return str(value.path)
    # Gf.Quat*: serialize as [w, x, y, z] (matches ROS2ServicePrim & IsaacSimBackend).
    if hasattr(value, "GetReal") and hasattr(value, "GetImaginary"):
        imag = value.GetImaginary()
        return [float(value.GetReal()), float(imag[0]), float(imag[1]), float(imag[2])]
    # Gf.Matrix*: serialize as nested list of rows.
    if hasattr(value, "GetRow") and "Matrix" in type(value).__name__:
        dim = len(value)
        return [[float(x) for x in value.GetRow(r)] for r in range(dim)]
    # Vectors, tuples, VtArrays, lists
    if not isinstance(value, (bytes, bytearray)):
        try:
            iterator = iter(value)
        except TypeError:
            pass
        else:
            return [_to_jsonable(item) for item in iterator]
    return str(value)


def usd_value_to_json(value: Any) -> str:
    """Serialize a USD attribute value to JSON string."""
    return json.dumps(_to_jsonable(value))


def _resolve_gf(gf_mod: Any) -> Any:
    if gf_mod is not None:
        return gf_mod
    from pxr import Gf

    return Gf


def _resolve_sdf(sdf_mod: Any) -> Any:
    if sdf_mod is not None:
        return sdf_mod
    from pxr import Sdf

    return Sdf


def _convert_scalar_or_composite(parsed: Any, t: str, *, gf_mod: Any, sdf_mod: Any) -> Any:
    if t in _SCALAR_CONVERTERS:
        if isinstance(parsed, (list, dict)):
            raise ValueError(f"Expected scalar JSON value for '{t}', got {type(parsed).__name__}")
        return _SCALAR_CONVERTERS[t](parsed)

    if t == "asset":
        if not isinstance(parsed, str):
            raise ValueError(f"Expected string JSON value for 'asset', got {type(parsed).__name__}")
        return _resolve_sdf(sdf_mod).AssetPath(parsed)

    if t in _QUAT_TYPES:
        if not isinstance(parsed, (list, tuple)) or len(parsed) != 4:
            raise ValueError(f"Expected 4-element [w, x, y, z] list for '{t}', got {parsed!r}")
        gf = _resolve_gf(gf_mod)
        cls_name = {"quatd": "Quatd", "quatf": "Quatf", "quath": "Quath"}[t]
        w, x, y, z = (float(c) for c in parsed)
        return getattr(gf, cls_name)(w, x, y, z)

    if t in _VEC_SPECS:
        gf_cls_name, expected_len, cast_fn = _VEC_SPECS[t]
        if not isinstance(parsed, (list, tuple)) or len(parsed) != expected_len:
            raise ValueError(f"Expected {expected_len}-element list for '{t}', got {parsed!r}")
        gf = _resolve_gf(gf_mod)
        return getattr(gf, gf_cls_name)(*(cast_fn(c) for c in parsed))

    if t in _MATRIX_SPECS:
        gf_cls_name, dim = _MATRIX_SPECS[t]
        if not isinstance(parsed, (list, tuple)):
            raise ValueError(f"Expected matrix list for '{t}', got {parsed!r}")
        if len(parsed) == dim and all(isinstance(row, (list, tuple)) and len(row) == dim for row in parsed):
            flat = [float(c) for row in parsed for c in row]
        elif len(parsed) == dim * dim:
            flat = [float(c) for c in parsed]
        else:
            raise ValueError(f"Expected {dim}x{dim} nested or {dim*dim}-flat list for '{t}', got {parsed!r}")
        gf = _resolve_gf(gf_mod)
        return getattr(gf, gf_cls_name)(*flat)

    raise ValueError(f"Unsupported USD attribute type '{t}'")


def json_to_usd_value(
    raw_json: str,
    type_name: str,
    *,
    gf_mod: Any = None,
    sdf_mod: Any = None,
) -> Any:
    """Deserialize a JSON string into a USD-typed value matching ``type_name``."""
    parsed = json.loads(raw_json)
    t = str(type_name or "").strip()
    if t.endswith("[]"):
        if not isinstance(parsed, list):
            raise ValueError(f"Expected JSON list for array type '{t}', got {type(parsed).__name__}")
        elem_type = t[:-2]
        return [
            _convert_scalar_or_composite(item, elem_type, gf_mod=gf_mod, sdf_mod=sdf_mod)
            for item in parsed
        ]
    return _convert_scalar_or_composite(parsed, t, gf_mod=gf_mod, sdf_mod=sdf_mod)


def _iter_prim_subtree(root: Any):
    """Iterate ``root`` and all descendants, using ``Usd.PrimRange`` when available."""
    try:
        from pxr import Usd

        for prim in Usd.PrimRange(root):
            yield prim
        return
    except Exception:
        pass

    stack = [root]
    while stack:
        prim = stack.pop(0)
        yield prim
        children = getattr(prim, "GetChildren", lambda: ())()
        if children:
            stack = list(children) + stack


def _read_attr_value(attr: Any) -> Any:
    val = attr.Get()
    if val is None and getattr(attr, "GetNumTimeSamples", lambda: 0)() > 0:
        try:
            from pxr import Usd

            val = attr.Get(Usd.TimeCode.EarliestTime())
        except Exception:
            val = attr.Get(0)
    return val


def handle_get_prims(stage: Any, request: Any, response: Any) -> Any:
    """Populate ``GetPrims.Response`` from ``stage``."""
    if stage is None:
        response.success = False
        response.message = "No USD stage is currently open"
        return response

    raw_path = (getattr(request, "path", "") or "").strip()
    if not raw_path or raw_path == "/":
        prims = stage.Traverse()
    else:
        root = stage.GetPrimAtPath(raw_path)
        if not root or not root.IsValid():
            response.success = False
            response.message = f"Prim '{raw_path}' does not exist"
            return response
        prims = _iter_prim_subtree(root)

    paths: list[str] = []
    types: list[str] = []
    for prim in prims:
        paths.append(str(prim.GetPath()))
        types.append(str(prim.GetTypeName()))
    response.paths = paths
    response.types = types
    response.success = True
    response.message = ""
    return response


def handle_get_prim_attributes(stage: Any, request: Any, response: Any) -> Any:
    """Populate ``GetPrimAttributes.Response`` from ``stage``."""
    if stage is None:
        response.success = False
        response.message = "No USD stage is currently open"
        return response

    path = (getattr(request, "path", "") or "").strip()
    prim = stage.GetPrimAtPath(path) if path else None
    if not prim or not prim.IsValid():
        response.success = False
        response.message = f"Prim '{path}' does not exist"
        return response

    names: list[str] = []
    displays: list[str] = []
    types: list[str] = []
    for attr in prim.GetAttributes():
        name = str(attr.GetName())
        names.append(name)
        displays.append(str(attr.GetDisplayName() or name))
        types.append(str(attr.GetTypeName()))
    response.names = names
    response.displays = displays
    response.types = types
    response.success = True
    response.message = ""
    return response


def handle_get_prim_attribute(stage: Any, request: Any, response: Any) -> Any:
    """Populate ``GetPrimAttribute.Response`` from ``stage``."""
    if stage is None:
        response.success = False
        response.message = "No USD stage is currently open"
        return response

    path = (getattr(request, "path", "") or "").strip()
    attr_name = (getattr(request, "attribute", "") or "").strip()
    prim = stage.GetPrimAtPath(path) if path else None
    if not prim or not prim.IsValid():
        response.success = False
        response.message = f"Prim '{path}' does not exist"
        return response

    attr = prim.GetAttribute(attr_name) if attr_name else None
    if not attr or not attr.IsValid():
        response.success = False
        response.message = f"Attribute '{attr_name}' on '{path}' does not exist"
        return response

    val = _read_attr_value(attr)
    if val is None:
        response.success = False
        response.message = f"Attribute '{attr_name}' on '{path}' has no value"
        return response

    response.value = usd_value_to_json(val)
    response.type = str(attr.GetTypeName())
    response.success = True
    response.message = ""
    return response


def handle_set_prim_attribute(stage: Any, request: Any, response: Any) -> Any:
    """Apply ``SetPrimAttribute.Request`` onto ``stage`` and populate response."""
    if stage is None:
        response.success = False
        response.message = "No USD stage is currently open"
        return response

    path = (getattr(request, "path", "") or "").strip()
    attr_name = (getattr(request, "attribute", "") or "").strip()
    prim = stage.GetPrimAtPath(path) if path else None
    if not prim or not prim.IsValid():
        response.success = False
        response.message = f"Prim '{path}' does not exist"
        return response

    attr = prim.GetAttribute(attr_name) if attr_name else None
    if not attr or not attr.IsValid():
        response.success = False
        response.message = f"Attribute '{attr_name}' on '{path}' does not exist"
        return response

    try:
        converted = json_to_usd_value(str(getattr(request, "value", "")), str(attr.GetTypeName()))
        ok = attr.Set(converted)
    except Exception as exc:
        response.success = False
        response.message = f"Failed to set '{attr_name}' on '{path}': {exc}"
        return response

    if ok is False:
        response.success = False
        response.message = f"USD refused to set attribute '{attr_name}' on '{path}'"
        return response

    response.success = True
    response.message = ""
    return response


def is_prim_service_enabled(settings: Any = None) -> bool:
    """Return True unless explicitly disabled by env or Carb settings."""
    raw_env = os.environ.get("FASIM_ENABLE_PRIM_SERVICE", "").strip().lower()
    if raw_env:
        if raw_env in ("0", "false", "no", "off"):
            return False
        if raw_env in ("1", "true", "yes", "on"):
            return True
    if settings is not None:
        val = settings.get("/exts/fasim.ros2.nodes/enable_prim_service")
        if val is not None:
            return bool(val)
    return True


def _get_current_stage() -> Any:
    import omni.usd

    ctx = omni.usd.get_context()
    return ctx.get_stage() if ctx is not None else None


class PrimServiceManager:
    """Singleton manager owning the extension-level ROS 2 USD prim services."""

    def __init__(self, *, stage_getter: Any = None) -> None:
        self._stage_getter = stage_getter or _get_current_stage
        self._context: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._services: list[Any] = []
        self._spin_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._lock = threading.Lock()
        self._started = False

    @property
    def started(self) -> bool:
        return self._started

    def _run_on_main_thread(self, fn: Any, request: Any, response: Any) -> Any:
        def _invoke() -> Any:
            stage = self._stage_getter()
            return fn(stage, request, response)

        loop = self._loop
        if loop is not None and loop.is_running():
            async def _coro() -> Any:
                return _invoke()

            try:
                if asyncio.get_running_loop() is loop:
                    return _invoke()
            except RuntimeError:
                pass
            return asyncio.run_coroutine_threadsafe(_coro(), loop).result(timeout=_SERVICE_CALL_TIMEOUT_S)
        return _invoke()

    def _wrap_handler(self, fn: Any):
        def _callback(request: Any, response: Any) -> Any:
            try:
                return self._run_on_main_thread(fn, request, response)
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                return response

        return _callback

    def start(self) -> bool:
        """Start the isolated ROS 2 context and register all 4 USD prim services."""
        import carb

        with self._lock:
            if self._started:
                return True

            try:
                import rclpy
                from isaac_ros2_messages.srv import (
                    GetPrimAttribute,
                    GetPrimAttributes,
                    GetPrims,
                    SetPrimAttribute,
                )
                from rclpy.executors import SingleThreadedExecutor
            except Exception as exc:
                carb.log_warn(f"[fasim.ros2.nodes] PrimServiceManager unavailable: {exc}")
                return False

            try:
                self._loop = asyncio.get_running_loop()
            except RuntimeError:
                self._loop = None

            context = rclpy.Context()
            rclpy.init(context=context, args=None)
            node = rclpy.create_node("fasim_prim_service", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)

            specs = (
                (GetPrims, "/get_prims", handle_get_prims),
                (GetPrimAttributes, "/get_prim_attributes", handle_get_prim_attributes),
                (GetPrimAttribute, "/get_prim_attribute", handle_get_prim_attribute),
                (SetPrimAttribute, "/set_prim_attribute", handle_set_prim_attribute),
            )
            services = [
                node.create_service(srv_type, srv_name, self._wrap_handler(handler))
                for srv_type, srv_name, handler in specs
            ]

            self._stop_event.clear()
            spin_thread = threading.Thread(
                target=self._spin_loop,
                args=(context, executor),
                name="fasim_prim_service_spin",
                daemon=True,
            )
            self._context = context
            self._node = node
            self._executor = executor
            self._services = services
            self._spin_thread = spin_thread
            self._started = True
            spin_thread.start()

            carb.log_info(
                "[fasim.ros2.nodes] PrimServiceManager started: "
                "/get_prims, /get_prim_attributes, /get_prim_attribute, /set_prim_attribute"
            )
            return True

    def _spin_loop(self, context: Any, executor: Any) -> None:
        while not self._stop_event.is_set() and context.ok():
            try:
                executor.spin_once(timeout_sec=0.1)
            except Exception:
                if self._stop_event.is_set() or not context.ok():
                    break

    def stop(self) -> None:
        """Stop the ROS 2 spin thread and tear down services cleanly (idempotent)."""
        with self._lock:
            self._stop_event.set()
            spin_thread = self._spin_thread
            node = self._node
            executor = self._executor
            context = self._context
            services = list(self._services)

            self._spin_thread = None
            self._node = None
            self._executor = None
            self._context = None
            self._services = []
            self._started = False

        if spin_thread is not None and spin_thread.is_alive():
            spin_thread.join(timeout=2.0)

        for srv in services:
            try:
                if node is not None:
                    node.destroy_service(srv)
            except Exception:
                pass
        if executor is not None:
            try:
                if node is not None:
                    executor.remove_node(node)
            except Exception:
                pass
            try:
                executor.shutdown()
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if context is not None:
            try:
                if context.ok():
                    import rclpy

                    rclpy.shutdown(context=context)
            except Exception:
                pass
