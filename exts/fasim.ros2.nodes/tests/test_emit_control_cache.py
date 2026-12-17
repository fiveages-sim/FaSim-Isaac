"""Unit tests for emit_control cache key behavior."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

EMIT_CONTROL_PATH = (
    Path(__file__).resolve().parents[1]
    / "fasim"
    / "ros2"
    / "nodes"
    / "emit_control.py"
)


@pytest.fixture(scope="module")
def emit_mod():
    spec = importlib.util.spec_from_file_location("emit_control_cache_test", EMIT_CONTROL_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _parse_key(emit_mod, info_file: str) -> str:
    argv = [
        "--robot",
        "fiveages_w2",
        "--type",
        "rg75",
        "--mode",
        "full_body",
        "--enable-arms-target-manager",
        "false",
        "--update-rate",
        "200",
        "--isaac-prim-path",
        "/World/FiveAges_W2/base_link",
    ]
    if info_file:
        argv.extend(["--info-file", info_file])
    args = emit_mod._parse_args(argv)
    return emit_mod._cache_key(args)


def test_cache_key_distinguishes_info_file(emit_mod):
    k_empty = _parse_key(emit_mod, "")
    k_fixed = _parse_key(emit_mod, "fixed_base_tcp")
    k_mobile = _parse_key(emit_mod, "mobile_base_tcp")

    assert len({k_empty, k_fixed, k_mobile}) == 3


def test_cache_key_strips_info_file_whitespace(emit_mod):
    k_clean = _parse_key(emit_mod, "mobile_base_tcp")
    k_padded = _parse_key(emit_mod, "  mobile_base_tcp  ")

    assert k_clean == k_padded
