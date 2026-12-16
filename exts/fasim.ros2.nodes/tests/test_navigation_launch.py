"""Unit tests for OgnNavigationLaunch robot variant resolution."""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path
from unittest import mock

import pytest

NODES_DIR = (
    Path(__file__).resolve().parents[1]
    / "fasim"
    / "ros2"
    / "nodes"
    / "ogn"
    / "python"
    / "nodes"
)


def _load_nav_module():
    carb_stub = types.ModuleType("carb")
    carb_stub.log_info = lambda *_a, **_kw: None
    carb_stub.log_warn = lambda *_a, **_kw: None
    carb_stub.log_error = lambda *_a, **_kw: None

    og_stub = types.ModuleType("omni.graph.core")
    og_stub.Database = object

    omni_stub = types.ModuleType("omni")
    omni_graph_stub = types.ModuleType("omni.graph")
    omni_timeline_stub = types.ModuleType("omni.timeline")
    omni_usd_stub = types.ModuleType("omni.usd")

    fasim_pkg = types.ModuleType("fasim")
    fasim_ros2_pkg = types.ModuleType("fasim.ros2")
    fasim_nodes_pkg = types.ModuleType("fasim.ros2.nodes")
    host_ros_stub = types.ModuleType("fasim.ros2.nodes.host_ros")
    host_ros_stub.build_sourced_command = lambda *_a, **_kw: ([], {})
    host_ros_stub.signal_process_group = lambda *_a, **_kw: None

    stubs = {
        "carb": carb_stub,
        "omni": omni_stub,
        "omni.graph": omni_graph_stub,
        "omni.graph.core": og_stub,
        "omni.timeline": omni_timeline_stub,
        "omni.usd": omni_usd_stub,
        "fasim": fasim_pkg,
        "fasim.ros2": fasim_ros2_pkg,
        "fasim.ros2.nodes": fasim_nodes_pkg,
        "fasim.ros2.nodes.host_ros": host_ros_stub,
    }
    spec = importlib.util.spec_from_file_location("ogn_navigation_launch_test", NODES_DIR / "OgnNavigationLaunch.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, stubs):
        spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def nav_mod():
    return _load_nav_module()


def _make_fake_stage(prim_variants: dict[str, str]):
    class _VSet:
        def __init__(self, value: str) -> None:
            self._value = value

        def GetVariantSelection(self) -> str:
            return self._value

    class _VSets:
        def __init__(self, value: str | None) -> None:
            self._value = value

        def HasVariantSet(self, name: str) -> bool:
            return name == "Robot" and self._value is not None

        def GetVariantSet(self, name: str) -> _VSet:
            assert name == "Robot"
            assert self._value is not None
            return _VSet(self._value)

    class _Prim:
        def __init__(self, value: str | None) -> None:
            self._value = value

        def IsValid(self) -> bool:
            return True

        def GetVariantSets(self) -> _VSets:
            return _VSets(self._value)

    class _Stage:
        def GetPrimAtPath(self, path: str):
            if path in prim_variants:
                return _Prim(prim_variants[path])
            return None

    return _Stage()


def _make_db(
    *,
    robot: str = "",
    target_prim: list[str] | None = None,
    node_prim_path: str | None = None,
):
    inputs = types.SimpleNamespace(
        launchPackage="robot_common_launch",
        launchFile="navigation_isaac_gt.launch.py",
        map="",
        paramsFile="",
        robot=robot,
        targetPrim=target_prim or [],
        nav2Profile="map_only",
        scanTopic="/scan",
        odomTopic="/odom",
        useSimTime=True,
        useRviz=False,
        publishMapOdomTf=False,
        publishMapWorldTf=True,
        extraArgs="",
        logFile="",
    )
    abi_node = (
        types.SimpleNamespace(get_prim_path=lambda: node_prim_path)
        if node_prim_path is not None
        else None
    )
    return types.SimpleNamespace(inputs=inputs, abi_node=abi_node)


def test_build_argv_explicit_robot(nav_mod):
    db = _make_db(robot="fiveages_w2")
    argv, _ = nav_mod._build_argv(db)
    assert "robot:=fiveages_w2" in argv


def test_build_argv_from_target_prim(nav_mod):
    fake_stage = _make_fake_stage({"/World/FiveAges_W2": "fiveages_w2"})
    ctx = types.SimpleNamespace(get_stage=lambda: fake_stage)
    usd_mod = types.ModuleType("omni.usd")
    usd_mod.get_context = lambda: ctx
    omni_mod = types.ModuleType("omni")
    omni_mod.usd = usd_mod
    with mock.patch.dict(sys.modules, {"omni": omni_mod, "omni.usd": usd_mod}):
        db = _make_db(target_prim=["/World/FiveAges_W2"])
        argv, _ = nav_mod._build_argv(db)
    assert "robot:=fiveages_w2" in argv


def test_build_argv_fallbacks_to_node_prim_path(nav_mod):
    fake_stage = _make_fake_stage({"/World/FiveAges_W2": "fiveages_w2"})
    ctx = types.SimpleNamespace(get_stage=lambda: fake_stage)
    usd_mod = types.ModuleType("omni.usd")
    usd_mod.get_context = lambda: ctx
    omni_mod = types.ModuleType("omni")
    omni_mod.usd = usd_mod
    with mock.patch.dict(sys.modules, {"omni": omni_mod, "omni.usd": usd_mod}):
        db = _make_db(
            target_prim=[],
            node_prim_path="/World/FiveAges_W2/Graph/ROS_Navigation/NavigationLaunch",
        )
        argv, _ = nav_mod._build_argv(db)
    assert "robot:=fiveages_w2" in argv
