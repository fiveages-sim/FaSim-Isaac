"""Shared, machine-local SDG paths for the CLI and Isaac launcher."""
import argparse
import json
import os
from pathlib import Path
import shlex

KEYS = {"data_root": "FASIM_SDG_DATA", "runtime_dir": "FASIM_SDG_RUNTIME", "lerobot_repo": "LEROBOT_ROS2_DIR"}
PROFILE = Path(__file__).resolve().parents[3] / "config/sdg.local.json"


def main():
    parser = argparse.ArgumentParser(description="保存本机 SDG 路径；重启 Isaac 后生效，不移动已有数据。")
    for flag in KEYS:
        parser.add_argument("--" + flag.replace("_", "-"))
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--shell", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        saved = json.loads(PROFILE.read_text()) if PROFILE.exists() else {}
        if not isinstance(saved, dict) or any(k not in KEYS.values() or not isinstance(v, str) for k, v in saved.items()):
            raise ValueError("配置必须是受支持环境变量到路径字符串的映射")
    except (ValueError, OSError) as exc:
        parser.error(f"{PROFILE}: {exc}")
    changes = {env: str(Path(os.path.expandvars(getattr(args, flag))).expanduser().resolve())
               for flag, env in KEYS.items() if getattr(args, flag) is not None}
    if changes:
        if args.shell or args.show:
            parser.error("--show/--shell 不能与写入参数一起使用")
        saved.update(changes)
        PROFILE.parent.mkdir(parents=True, exist_ok=True)
        temporary = PROFILE.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(saved, ensure_ascii=False, indent=2) + "\n")
        temporary.replace(PROFILE)
    if args.shell:
        for env, value in saved.items():
            if not os.environ.get(env):
                print(f"export {env}={shlex.quote(value)}")
    else:
        effective = {env: os.environ.get(env) or saved.get(env) for env in KEYS.values()}
        print(json.dumps({"profile": str(PROFILE), "saved": saved, "effective_overrides": effective}, ensure_ascii=False, indent=2))
        if changes:
            print("已保存；重启 Isaac 及重新调用 sdg.sh 后生效。已有环境变量优先，不移动数据。")


if __name__ == "__main__":
    main()
