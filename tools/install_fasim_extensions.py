#!/usr/bin/env python3
"""Install or check the in-process FaSim extensions in a local Isaac Sim tree."""
import argparse
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile

try:
    import tomllib
except ImportError:
    sys.exit("安装检查需要 Python 3.11+（参考环境为 Ubuntu 24.04 / Python 3.12）")

ROOT = Path(__file__).resolve().parents[1]
EXTENSIONS = ("fasim.replicator.sdg", "fasim.ros2.nodes", "fasim.steering.nodes")
PROFILES = ("", ".fabric", ".newton", ".streaming", ".newton.streaming")


def kit_update(path):
    """Preserve comments, line endings and existing dependency options."""
    original = path.read_bytes()
    text = original.decode("utf-8")
    try:
        deps = tomllib.loads(text).get("dependencies")
        header = re.search(r"(?m)^[ \t]*\[dependencies\][ \t]*(?:#[^\r\n]*)?\r?$", text)
        if not isinstance(deps, dict) or not header:
            raise ValueError("缺少 [dependencies]")
        missing = [name for name in EXTENSIONS if name not in deps]
        if any(not isinstance(deps.get(name, {}), dict) for name in EXTENSIONS):
            raise ValueError("扩展依赖须为 TOML 表")
        if not missing:
            return None
        newline = "\r\n" if "\r\n" in text else "\n"
        extra = "".join(f'"{name}" = {{}}{newline}' for name in missing)
        # Keep any comment on the original header.
        updated = text[:header.end()].rstrip("\r") + newline + extra + text[header.end():].removeprefix("\n")
        if not set(EXTENSIONS).issubset(tomllib.loads(updated)["dependencies"]):
            raise ValueError("扩展依赖写入校验失败")
        return updated.encode("utf-8")
    except ValueError as exc:
        raise ValueError(f"{path}: {exc}") from exc


def write_kit(path, data):
    backup = path.with_name(path.name + ".bak.fasim")
    if not os.path.lexists(backup):
        shutil.copy2(path, backup)
    elif backup.is_symlink() or not backup.is_file():
        raise ValueError(f"请检查备份路径 {backup}")
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temp = Path(stream.name)
    try:
        temp.write_bytes(data)
        shutil.copymode(path, temp)
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def plan(isaac):
    links, updates = {}, {}
    if not isaac.is_dir():
        raise ValueError(f"找不到 Isaac Sim 目录 {isaac}，请检查 ISAACSIM_DIR")
    for name in EXTENSIONS:
        source = ROOT / "exts" / name
        manifest = source / "config/extension.toml"
        if not manifest.is_file():
            raise ValueError(f"缺少扩展清单 {manifest}")
        link = isaac / "extsUser" / name
        if not os.path.lexists(link):
            links[link] = source
        elif not link.is_symlink() or link.resolve() != source.resolve():
            raise ValueError(f"{link} 已被占用或指向其他仓库，请先核对并移走旧项")
    kits = [isaac / "apps" / f"isaacsim.exp.full{suffix}.kit" for suffix in PROFILES]
    present = [p for p in kits if p.is_file()]
    if not present:
        raise ValueError(f"{isaac}/apps 下找不到支持的 full Kit 配置")
    for kit in present:
        target = kit.resolve()
        data = kit_update(target)
        if data:
            updates[target] = data
    return links, updates, present


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("isaac", type=Path)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    isaac = args.isaac.expanduser().resolve()
    print(f"Isaac Sim 目录 {isaac}")
    links, updates, kits = plan(isaac)
    if args.check and (links or updates):
        for path in [*links, *updates]:
            print(f"未安装或依赖不完整 {path}", file=sys.stderr)
        sys.exit("请执行 ./init.sh --install-sdg")
    for link, source in links.items():
        link.parent.mkdir(exist_ok=True)
        link.symlink_to(source, target_is_directory=True)
    for kit, data in updates.items():
        write_kit(kit, data)
    if links or updates:
        pending, missing, _ = plan(isaac)
        if pending or missing:
            raise ValueError("安装后复检失败")
    print("扩展链接与 Kit 依赖校验通过", ", ".join(EXTENSIONS))
    print("已检查", ", ".join(p.name for p in kits))
    has_newton = any(p.name.endswith("full.newton.kit") for p in kits) or any(
        "isaacsim.physics.newton" in tomllib.loads(p.read_text(encoding="utf-8")).get("dependencies", {})
        for p in kits
    )
    if not has_newton:
        print("警告：缺少 Newton 支持（未见 full.newton.kit 或 isaacsim.physics.newton 依赖），请核对启动环境。", file=sys.stderr)
    print("实际加载情况须在启动 Isaac 后用 ./exts/fasim.replicator.sdg/scripts/sdg.sh doctor 检查。")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(f"FaSim 扩展检查或安装失败：{exc}")
