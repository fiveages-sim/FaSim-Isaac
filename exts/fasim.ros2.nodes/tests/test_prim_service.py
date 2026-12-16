"""Unit tests for the process-singleton USD prim ROS 2 service helpers."""

from __future__ import annotations

import asyncio
import importlib.util
import json
import sys
import threading
import types
from pathlib import Path
from unittest import mock

import pytest

MOD_PATH = (
    Path(__file__).resolve().parents[1]
    / "fasim"
    / "ros2"
    / "nodes"
    / "prim_service.py"
)


@pytest.fixture(scope="module")
def prim_mod():
    spec = importlib.util.spec_from_file_location("fasim_prim_service_test", MOD_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _FakeQuat:
    def __init__(self, w: float, x: float, y: float, z: float) -> None:
        self._w = w
        self._xyz = (x, y, z)

    def GetReal(self) -> float:
        return self._w

    def GetImaginary(self) -> tuple[float, float, float]:
        return self._xyz


class _Matrix4d:
    def __init__(self, *vals: float) -> None:
        assert len(vals) == 16
        self._rows = [list(vals[r * 4 : (r + 1) * 4]) for r in range(4)]

    def __len__(self) -> int:
        return 4

    def GetRow(self, r: int) -> list[float]:
        return self._rows[r]


class _FakeAssetPath:
    def __init__(self, path: str) -> None:
        self.path = path
        self.resolvedPath = f"/resolved/{path}"


class _FakeGf:
    class Quatd(_FakeQuat):
        pass

    class Quatf(_FakeQuat):
        pass

    class Quath(_FakeQuat):
        pass

    class Vec2d(tuple):
        def __new__(cls, *args):
            return super().__new__(cls, args)

    class Vec2f(Vec2d):
        pass

    class Vec2i(Vec2d):
        pass

    class Vec3d(tuple):
        def __new__(cls, *args):
            return super().__new__(cls, args)

    class Vec3f(Vec3d):
        pass

    class Vec3h(Vec3d):
        pass

    class Vec3i(Vec3d):
        pass

    class Vec4d(tuple):
        def __new__(cls, *args):
            return super().__new__(cls, args)

    class Vec4f(Vec4d):
        pass

    class Matrix4d(_Matrix4d):
        pass


class _FakeSdf:
    AssetPath = _FakeAssetPath


class _FakeAttr:
    def __init__(
        self,
        name: str,
        type_name: str,
        value,
        *,
        display_name: str = "",
        valid: bool = True,
        allow_set: bool = True,
    ) -> None:
        self._name = name
        self._type_name = type_name
        self._value = value
        self._display_name = display_name
        self._valid = valid
        self._allow_set = allow_set

    def IsValid(self) -> bool:
        return self._valid

    def GetName(self) -> str:
        return self._name

    def GetDisplayName(self) -> str:
        return self._display_name

    def GetTypeName(self) -> str:
        return self._type_name

    def Get(self, _time=None):
        return self._value

    def Set(self, value) -> bool:
        if not self._allow_set:
            return False
        self._value = value
        return True

    def GetNumTimeSamples(self) -> int:
        return 0


class _FakePrim:
    def __init__(self, path: str, type_name: str, attrs: dict[str, _FakeAttr] | None = None):
        self._path = path
        self._type_name = type_name
        self._attrs = attrs or {}
        self._children: list[_FakePrim] = []

    def IsValid(self) -> bool:
        return True

    def GetPath(self) -> str:
        return self._path

    def GetTypeName(self) -> str:
        return self._type_name

    def GetChildren(self) -> list[_FakePrim]:
        return list(self._children)

    def GetAttributes(self) -> list[_FakeAttr]:
        return list(self._attrs.values())

    def GetAttribute(self, name: str):
        return self._attrs.get(name)


class _FakeStage:
    def __init__(self, prims: dict[str, _FakePrim]) -> None:
        self._prims = prims

    def Traverse(self) -> list[_FakePrim]:
        return list(self._prims.values())

    def GetPrimAtPath(self, path: str):
        return self._prims.get(path)


def test_usd_value_to_json(prim_mod):
    assert prim_mod.usd_value_to_json(True) == "true"
    assert prim_mod.usd_value_to_json(42) == "42"
    assert prim_mod.usd_value_to_json(1.5) == "1.5"
    assert prim_mod.usd_value_to_json("hello") == '"hello"'
    assert prim_mod.usd_value_to_json(_FakeAssetPath("maps/a.yaml")) == '"maps/a.yaml"'
    assert prim_mod.usd_value_to_json((1.0, 2.0, 3.0)) == "[1.0, 2.0, 3.0]"
    # Quat serializes strictly as [w, x, y, z]
    assert prim_mod.usd_value_to_json(_FakeQuat(0.7, 0.1, -0.2, 0.3)) == "[0.7, 0.1, -0.2, 0.3]"
    mat = _Matrix4d(*range(16))
    assert json.loads(prim_mod.usd_value_to_json(mat))[1] == [4.0, 5.0, 6.0, 7.0]


def test_json_to_usd_value_scalars_and_composites(prim_mod):
    assert prim_mod.json_to_usd_value("true", "bool") is True
    assert prim_mod.json_to_usd_value("7", "int") == 7
    assert prim_mod.json_to_usd_value("2.5", "double") == 2.5
    assert prim_mod.json_to_usd_value('"world"', "token") == "world"

    asset = prim_mod.json_to_usd_value('"env/a.usda"', "asset", sdf_mod=_FakeSdf)
    assert isinstance(asset, _FakeAssetPath) and asset.path == "env/a.usda"

    vec = prim_mod.json_to_usd_value("[1, 2.5, -3]", "double3", gf_mod=_FakeGf)
    assert isinstance(vec, _FakeGf.Vec3d) and tuple(vec) == (1.0, 2.5, -3.0)

    quat = prim_mod.json_to_usd_value("[1.0, 0.0, 0.5, -0.5]", "quatd", gf_mod=_FakeGf)
    assert isinstance(quat, _FakeGf.Quatd)
    assert quat.GetReal() == 1.0 and quat.GetImaginary() == (0.0, 0.5, -0.5)

    arr = prim_mod.json_to_usd_value("[[1, 2, 3], [4, 5, 6]]", "float3[]", gf_mod=_FakeGf)
    assert len(arr) == 2 and isinstance(arr[0], _FakeGf.Vec3f) and tuple(arr[1]) == (4.0, 5.0, 6.0)

    with pytest.raises(ValueError):
        prim_mod.json_to_usd_value("[1, 2]", "double3", gf_mod=_FakeGf)
    with pytest.raises(ValueError):
        prim_mod.json_to_usd_value("[1, 2, 3]", "quatd", gf_mod=_FakeGf)
    with pytest.raises(json.JSONDecodeError):
        prim_mod.json_to_usd_value("{bad json", "double")


def test_handlers_get_and_set(prim_mod):
    root = _FakePrim("/World", "Xform")
    blade = _FakePrim(
        "/World/blade",
        "Xform",
        attrs={
            "xformOp:translate": _FakeAttr(
                "xformOp:translate", "double3", (0.1, 0.2, 0.3), display_name="Translate"
            ),
            "xformOp:orient": _FakeAttr("xformOp:orient", "quatd", _FakeQuat(1.0, 0.0, 0.0, 0.0)),
            "emptyAttr": _FakeAttr("emptyAttr", "double", None),
        },
    )
    root._children.append(blade)
    stage = _FakeStage({"/World": root, "/World/blade": blade})

    # get_prims (all & subtree & missing)
    resp = types.SimpleNamespace(paths=[], types=[], success=False, message="")
    prim_mod.handle_get_prims(stage, types.SimpleNamespace(path="/World"), resp)
    assert resp.success is True
    assert resp.paths == ["/World", "/World/blade"]

    missing_resp = types.SimpleNamespace(paths=[], types=[], success=True, message="")
    prim_mod.handle_get_prims(stage, types.SimpleNamespace(path="/World/missing"), missing_resp)
    assert missing_resp.success is False

    # get_prim_attributes
    attrs_resp = types.SimpleNamespace(names=[], displays=[], types=[], success=False, message="")
    prim_mod.handle_get_prim_attributes(stage, types.SimpleNamespace(path="/World/blade"), attrs_resp)
    assert attrs_resp.success is True
    assert attrs_resp.names == ["xformOp:translate", "xformOp:orient", "emptyAttr"]
    assert attrs_resp.displays[0] == "Translate"

    # get_prim_attribute
    get_resp = types.SimpleNamespace(value="", type="", success=False, message="")
    prim_mod.handle_get_prim_attribute(
        stage, types.SimpleNamespace(path="/World/blade", attribute="xformOp:translate"), get_resp
    )
    assert get_resp.success is True
    assert json.loads(get_resp.value) == [0.1, 0.2, 0.3]
    assert get_resp.type == "double3"

    # none value attribute fails cleanly
    none_resp = types.SimpleNamespace(value="", type="", success=True, message="")
    prim_mod.handle_get_prim_attribute(
        stage, types.SimpleNamespace(path="/World/blade", attribute="emptyAttr"), none_resp
    )
    assert none_resp.success is False

    # set_prim_attribute (translate + orient with mocked pxr.Gf)
    pxr_stub = types.ModuleType("pxr")
    pxr_stub.Gf = _FakeGf
    pxr_stub.Sdf = _FakeSdf
    with mock.patch.dict(sys.modules, {"pxr": pxr_stub}):
        set_resp = types.SimpleNamespace(success=False, message="")
        prim_mod.handle_set_prim_attribute(
            stage,
            types.SimpleNamespace(
                path="/World/blade", attribute="xformOp:translate", value="[1.0, -2.0, 3.5]"
            ),
            set_resp,
        )
        assert set_resp.success is True
        assert tuple(blade.GetAttribute("xformOp:translate").Get()) == (1.0, -2.0, 3.5)

        quat_resp = types.SimpleNamespace(success=False, message="")
        prim_mod.handle_set_prim_attribute(
            stage,
            types.SimpleNamespace(
                path="/World/blade", attribute="xformOp:orient", value="[0.5, 0.5, -0.5, 0.5]"
            ),
            quat_resp,
        )
        assert quat_resp.success is True
        new_q = blade.GetAttribute("xformOp:orient").Get()
        assert new_q.GetReal() == 0.5 and new_q.GetImaginary() == (0.5, -0.5, 0.5)

    # bad JSON set_prim_attribute reports error without raising
    bad_resp = types.SimpleNamespace(success=True, message="")
    prim_mod.handle_set_prim_attribute(
        stage,
        types.SimpleNamespace(path="/World/blade", attribute="xformOp:translate", value="not-json"),
        bad_resp,
    )
    assert bad_resp.success is False
    assert bad_resp.message


def test_is_prim_service_enabled(prim_mod, monkeypatch):
    monkeypatch.delenv("FASIM_ENABLE_PRIM_SERVICE", raising=False)
    assert prim_mod.is_prim_service_enabled(None) is True

    fake_settings = types.SimpleNamespace(get=lambda _k: False)
    assert prim_mod.is_prim_service_enabled(fake_settings) is False

    monkeypatch.setenv("FASIM_ENABLE_PRIM_SERVICE", "1")
    assert prim_mod.is_prim_service_enabled(fake_settings) is True
    monkeypatch.setenv("FASIM_ENABLE_PRIM_SERVICE", "0")
    assert prim_mod.is_prim_service_enabled(None) is False


def test_prim_service_manager_lifecycle_and_dispatch(prim_mod):
    registered: dict[str, object] = {}

    class _FakeContext:
        def __init__(self) -> None:
            self._ok = True

        def ok(self) -> bool:
            return self._ok

    class _FakeNode:
        def __init__(self, name: str, context=None) -> None:
            self.name = name
            self.context = context
            self.destroyed = False

        def create_service(self, _srv_type, srv_name: str, callback):
            registered[srv_name] = callback
            return types.SimpleNamespace(srv_name=srv_name)

        def destroy_service(self, _srv) -> None:
            pass

        def destroy_node(self) -> None:
            self.destroyed = True

    class _FakeExecutor:
        def __init__(self, context=None) -> None:
            self.context = context
            self.nodes = []

        def add_node(self, node) -> None:
            self.nodes.append(node)

        def remove_node(self, node) -> None:
            if node in self.nodes:
                self.nodes.remove(node)

        def spin_once(self, timeout_sec: float = 0.1) -> None:
            threading.Event().wait(0.01)

        def shutdown(self) -> None:
            pass

    rclpy_mod = types.ModuleType("rclpy")
    rclpy_mod.Context = _FakeContext
    rclpy_mod.init = lambda context=None, args=None: None
    rclpy_mod.create_node = lambda name, context=None: _FakeNode(name, context=context)
    rclpy_mod.shutdown = lambda context=None: setattr(context, "_ok", False)

    exec_mod = types.ModuleType("rclpy.executors")
    exec_mod.SingleThreadedExecutor = _FakeExecutor
    rclpy_mod.executors = exec_mod

    srv_mod = types.ModuleType("isaac_ros2_messages.srv")
    srv_mod.GetPrims = object()
    srv_mod.GetPrimAttributes = object()
    srv_mod.GetPrimAttribute = object()
    srv_mod.SetPrimAttribute = object()
    isaac_msgs_pkg = types.ModuleType("isaac_ros2_messages")
    isaac_msgs_pkg.srv = srv_mod

    carb_stub = types.ModuleType("carb")
    carb_stub.log_info = lambda *_a, **_kw: None
    carb_stub.log_warn = lambda *_a, **_kw: None

    prim = _FakePrim("/World/box", "Xform", attrs={"xformOp:translate": _FakeAttr("xformOp:translate", "double3", (1, 2, 3))})
    stage = _FakeStage({"/World/box": prim})

    caller_threads: list[int] = []
    main_tid = threading.get_ident()

    def _stage_getter():
        caller_threads.append(threading.get_ident())
        return stage

    mgr = prim_mod.PrimServiceManager(stage_getter=_stage_getter)
    with mock.patch.dict(
        sys.modules,
        {
            "carb": carb_stub,
            "rclpy": rclpy_mod,
            "rclpy.executors": exec_mod,
            "isaac_ros2_messages": isaac_msgs_pkg,
            "isaac_ros2_messages.srv": srv_mod,
        },
    ):
        assert mgr.start() is True
        assert mgr.start() is True  # idempotent
        assert set(registered.keys()) == {
            "/get_prims",
            "/get_prim_attributes",
            "/get_prim_attribute",
            "/set_prim_attribute",
        }

        # Exercise main-thread dispatch when loop is running
        loop = asyncio.new_event_loop()
        mgr._loop = loop
        async def _call_from_worker():
            def _worker():
                resp = types.SimpleNamespace(value="", type="", success=False, message="")
                return registered["/get_prim_attribute"](
                    types.SimpleNamespace(path="/World/box", attribute="xformOp:translate"), resp
                )
            return await asyncio.to_thread(_worker)

        main_tid = threading.get_ident()
        try:
            res = loop.run_until_complete(_call_from_worker())
        finally:
            loop.close()
        assert res.success is True
        assert json.loads(res.value) == [1, 2, 3]
        assert caller_threads == [main_tid]

        mgr.stop()
        mgr.stop()  # idempotent
        assert mgr.started is False
