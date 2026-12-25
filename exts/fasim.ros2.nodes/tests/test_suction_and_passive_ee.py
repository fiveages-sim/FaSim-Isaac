"""Unit tests for SurfaceGripperBridge routing helpers and passive EE normalization."""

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


def _load_module(name: str, path: Path, stubs: dict[str, types.ModuleType] | None = None):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, stubs or {}):
        spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def suction_mod():
    return _load_module("ogn_surface_gripper_bridge_test", NODES_DIR / "OgnSurfaceGripperBridge.py")


@pytest.fixture(scope="module")
def ctrl_launch_mod():
    carb_stub = types.ModuleType("carb")
    carb_stub.log_info = lambda *_a, **_kw: None
    carb_stub.log_warn = lambda *_a, **_kw: None
    carb_stub.log_error = lambda *_a, **_kw: None

    og_stub = types.ModuleType("omni.graph.core")
    og_stub.Database = object

    omni_stub = types.ModuleType("omni")
    omni_graph_stub = types.ModuleType("omni.graph")
    omni_timeline_stub = types.ModuleType("omni.timeline")
    isaac_stub = types.ModuleType("isaacsim")
    isaac_ros2_stub = types.ModuleType("isaacsim.ros2")
    isaac_ctrl_stub = types.ModuleType("isaacsim.ros2.control")
    isaac_ctrl_stub.Ros2ControlManager = object

    fasim_pkg = types.ModuleType("fasim")
    fasim_ros2_pkg = types.ModuleType("fasim.ros2")
    fasim_nodes_pkg = types.ModuleType("fasim.ros2.nodes")
    for sub in ("activate", "host_ros", "library_path", "publish_description"):
        pass

    activate_stub = types.ModuleType("fasim.ros2.nodes.activate")
    activate_stub.activate_controllers = lambda *_a, **_kw: None

    host_ros_stub = types.ModuleType("fasim.ros2.nodes.host_ros")
    for fn in ("find_workspace_setup", "prepare_host_ros_env", "resolve_ros_setup", "signal_process_group"):
        setattr(host_ros_stub, fn, lambda *_a, **_kw: None)

    lib_stub = types.ModuleType("fasim.ros2.nodes.library_path")
    lib_stub.ensure_isaac_ros2_library_path = lambda *_a, **_kw: None

    pub_stub = types.ModuleType("fasim.ros2.nodes.publish_description")
    pub_stub.RobotDescriptionPublisher = object

    stubs = {
        "yaml": types.ModuleType("yaml"),
        "carb": carb_stub,
        "omni": omni_stub,
        "omni.graph": omni_graph_stub,
        "omni.graph.core": og_stub,
        "omni.timeline": omni_timeline_stub,
        "isaacsim": isaac_stub,
        "isaacsim.ros2": isaac_ros2_stub,
        "isaacsim.ros2.control": isaac_ctrl_stub,
        "fasim": fasim_pkg,
        "fasim.ros2": fasim_ros2_pkg,
        "fasim.ros2.nodes": fasim_nodes_pkg,
        "fasim.ros2.nodes.activate": activate_stub,
        "fasim.ros2.nodes.host_ros": host_ros_stub,
        "fasim.ros2.nodes.library_path": lib_stub,
        "fasim.ros2.nodes.publish_description": pub_stub,
    }
    return _load_module("ogn_ros2_control_launch_test", NODES_DIR / "OgnROS2ControlLaunch.py", stubs)


def test_classify_suction_side(suction_mod):
    fn = suction_mod.classify_suction_side
    root = "/World/FiveAges_W2"
    assert fn("/World/FiveAges_W2/Left_Arm/link7/tcp/ysw_e70/SurfaceGripper", root) == "left"
    assert fn("/World/FiveAges_W2/Right_Arm/link7/tcp/ysw_e70/SurfaceGripper", root) == "right"
    assert fn("/World/FiveAges_W2/M6_CCS_left/RG75_Heavy_Left/SurfaceGripper", root) == "left"
    assert fn("/World/FiveAges_W2/M6_CCS_right/RG75_Heavy_Right/SurfaceGripper", root) == "right"
    assert fn("/World/CR5/link6/tcp/ysw_e70/SurfaceGripper", "/World/CR5") == "single"


def test_group_grippers_and_topics(suction_mod):
    root = "/World/FiveAges_W2"
    paths = [
        "/World/FiveAges_W2/Right_Arm/link7/tcp/ysw_e70/SurfaceGripper",
        "/World/FiveAges_W2/Left_Arm/link7/tcp/ysw_e70/SurfaceGripper",
        "/World/FiveAges_W2/Left_Arm/link7/tcp/ysw_e70/SurfaceGripper_2",
    ]
    groups = suction_mod.group_grippers_by_side(paths, root)
    assert groups == {
        "left_suction_controller": [
            "/World/FiveAges_W2/Left_Arm/link7/tcp/ysw_e70/SurfaceGripper",
            "/World/FiveAges_W2/Left_Arm/link7/tcp/ysw_e70/SurfaceGripper_2",
        ],
        "right_suction_controller": [
            "/World/FiveAges_W2/Right_Arm/link7/tcp/ysw_e70/SurfaceGripper",
        ],
    }
    assert suction_mod.controller_topic("left_suction_controller", "target_command") == "left_suction_controller/target_command"
    assert suction_mod.controller_topic("suction_controller", "is_gripped") == "suction_controller/is_gripped"
    assert suction_mod.normalize_namespace("/w2_01/") == "w2_01"


def test_newton_weld_eq_data_math(suction_mod):
    import math

    # Part at (1.2, -0.3, 0.8), gripper at (1.0, -0.3, 0.9) rotated +90 deg around Y
    c = math.cos(math.pi / 4.0)
    s = math.sin(math.pi / 4.0)
    q_grip = (c, 0.0, s, 0.0)
    q_part = (1.0, 0.0, 0.0, 0.0)
    p_grip = (1.0, -0.3, 0.9)
    p_part = (1.2, -0.3, 0.8)

    data = suction_mod.compute_mjwarp_weld_eq_data(p_part, q_part, p_grip, q_grip, torquescale=1.0)
    assert len(data) == 12
    # Check pos2 == pos1: p_grip + R(q_grip) @ anchor1 == p_part + R(q_part) @ anchor2
    anchor1 = data[0:3]
    p2_world = suction_mod._qrot(q_grip, anchor1)
    assert math.isclose(p_grip[0] + p2_world[0], p_part[0], abs_tol=1e-9)
    assert math.isclose(p_grip[1] + p2_world[1], p_part[1], abs_tol=1e-9)
    assert math.isclose(p_grip[2] + p2_world[2], p_part[2], abs_tol=1e-9)
    assert data[3:6] == [0.0, 0.0, 0.0]
    # Check q_part * relpose == q_grip
    relpose = data[6:10]
    q_check = suction_mod._qmul(q_part, relpose)
    for a, b in zip(q_check, q_grip):
        assert math.isclose(a, b, abs_tol=1e-9)
    assert data[10] == 1.0


@pytest.mark.parametrize(
    "joint_path,joint_name,scope_path,expected",
    [
        ("/World/FiveAges_W2/Left_Arm/link7/tcp/RG75/joints/left_gripper_joint", "left_gripper_joint", "/World/FiveAges_W2", "left"),
        ("/World/FiveAges_W2/Right_Arm/link7/tcp/RG75/joints/right_gripper_joint", "right_gripper_joint", "/World/FiveAges_W2", "right"),
        ("/World/G1D/left_hand_index_1_joint", "left_hand_index_1_joint", "/World/G1D", "left"),
        ("/World/G1D/right_hand_index_1_joint", "right_hand_index_1_joint", "/World/G1D", "right"),
        ("/World/CR5/link6/tcp/AG2F90/joints/gripper_joint", "gripper_joint", "/World/CR5", "single"),
    ],
)
def test_classify_ee_joint_side(ctrl_launch_mod, joint_path, joint_name, scope_path, expected):
    assert ctrl_launch_mod._classify_ee_joint_side(joint_path, joint_name, scope_path) == expected


def test_resolve_robot_name_from_robot_variant(ctrl_launch_mod, monkeypatch):
    selections = {
        "/World/FiveAges_W2": "robot",
        "/World/FiveAges_S2": "robot",
        "/World/FiveAges_S2R": "fiveages_s2r",
    }
    monkeypatch.setattr(
        ctrl_launch_mod,
        "_read_variant_selection",
        lambda path, _variant_set: selections.get(path, ""),
    )

    assert ctrl_launch_mod._resolve_robot_name("/World/FiveAges_W2/base_link", "") == "fiveages_w2"
    assert ctrl_launch_mod._resolve_robot_name("/World/FiveAges_S2/root_joint", "") == "fiveages_s2"
    assert ctrl_launch_mod._resolve_robot_name("/World/FiveAges_S2R/root_joint", "") == "fiveages_s2r"
    assert ctrl_launch_mod._resolve_robot_name("/World/FiveAges_S2/root_joint", "custom_robot") == "custom_robot"


@pytest.mark.parametrize(
    "variants,type_input,ee_sides,expected",
    [
        # LinkReal asymmetric passive + active: Left_Arm.EE=hook_type1 (no left USD joints), Right_Arm.EE=RG75
        (
            {"/World/FiveAges_W2/Left_Arm": {"EE": "hook_type1"}, "/World/FiveAges_W2/Right_Arm": {"EE": "RG75"}},
            "",
            {"right"},
            ("", "none", "rg75", True),
        ),
        # Asymmetric suction + gripper
        (
            {"/World/FiveAges_W2/Left_Arm": {"EE": "ysw_e70"}, "/World/FiveAges_W2/Right_Arm": {"EE": "RG75"}},
            "",
            {"right"},
            ("", "none", "rg75", True),
        ),
        # Dual arbitrary passive tools (no USD EE joints on either side)
        (
            {"/World/FiveAges_W2/Left_Arm": {"EE": "custom_tool_xyz"}, "/World/FiveAges_W2/Right_Arm": {"EE": "custom_tool_xyz"}},
            "",
            set(),
            ("", "", "", False),
        ),
        # Dual active grippers
        (
            {"/World/FiveAges_W2/Left_Arm": {"EE": "RG75"}, "/World/FiveAges_W2/Right_Arm": {"EE": "RG75"}},
            "",
            {"left", "right"},
            ("rg75", "rg75", "rg75", True),
        ),
        # Single-arm passive vs active
        (
            {"/World/CR5": {"EE": "ysw_e70"}},
            "",
            set(),
            ("", "", "", False),
        ),
        (
            {"/World/CR5": {"EE": "AG2F90-C"}},
            "",
            {"single"},
            ("AG2F90-C", "", "", True),
        ),
        # Explicit inputs:type overrides USD
        (
            {"/World/FiveAges_W2/Left_Arm": {"EE": "ysw_e70"}, "/World/FiveAges_W2/Right_Arm": {"EE": "RG75"}},
            "rg75",
            {"right"},
            ("rg75", "", "", True),
        ),
    ],
)
def test_resolve_ee_launch_types_from_usd_joints(ctrl_launch_mod, variants, type_input, ee_sides, expected):
    root = "/World/FiveAges_W2" if "/World/FiveAges_W2/Left_Arm" in variants else "/World/CR5"
    prim_path = f"{root}/base_link" if root.endswith("FiveAges_W2") else root

    def fake_read(path, vset):
        return variants.get(path, {}).get(vset, "")

    with (
        mock.patch.object(ctrl_launch_mod, "_read_variant_selection", side_effect=fake_read),
        mock.patch.object(ctrl_launch_mod, "_iter_nested_ee_variant_hosts", return_value=[]),
        mock.patch.object(ctrl_launch_mod, "_usd_ee_joint_sides", return_value=ee_sides),
    ):
        assert ctrl_launch_mod._resolve_ee_launch_types(prim_path, type_input, True) == expected


@pytest.mark.parametrize("second_root", [False, True])
def test_nested_articulation_ee_scope(ctrl_launch_mod, second_root):
    """Pelvis and arms are sibling subtrees. Never claim another robot's DOFs."""
    pytest.importorskip("pxr.Usd")
    from pxr import Usd, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    robot = stage.DefinePrim("/World/robot", "Xform")
    for side in ("Left", "Right"):
        variants = robot.GetVariantSets().AddVariantSet("EE_" + side)
        variants.AddVariant("hand")
        variants.SetVariantSelection("hand")

    lower = "/World/robot/lower"
    target = lower + "/pelvis"
    UsdPhysics.ArticulationRootAPI.Apply(stage.DefinePrim(target, "Xform"))
    UsdPhysics.RevoluteJoint.Define(stage, lower + "/hip_joint")
    if second_root:
        UsdPhysics.ArticulationRootAPI.Apply(stage.DefinePrim("/World/robot/arms", "Xform"))
    for side in ("left", "right"):
        UsdPhysics.PrismaticJoint.Define(stage, f"/World/robot/arms/{side}_gripper_joint")

    scope = ctrl_launch_mod._synth_joint_scope_path(stage, target)
    assert scope == lower
    ee_scope = ctrl_launch_mod._ee_joint_scope_path(stage, target, scope)
    assert ee_scope == (lower if second_root else "/World/robot")
    sides = {
        ctrl_launch_mod._classify_ee_joint_side(str(p.GetPath()), p.GetName(), ee_scope)
        for p in ctrl_launch_mod._iter_usd_ee_joint_prims(stage, ee_scope)
    }
    assert sides == (set() if second_root else {"left", "right"})
