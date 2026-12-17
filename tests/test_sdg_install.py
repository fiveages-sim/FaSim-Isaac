"""Exercise the public init entry point against isolated, disposable Kit trees."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import tomllib
import unittest

ROOT = Path(__file__).resolve().parents[1]
NAMES = ("fasim.steering.nodes", "fasim.ros2.nodes", "fasim.replicator.sdg")


class InstallTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="sdg install ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / "FaSim"
        self.isaac = Path(tmp.name) / "Isaac Sim"
        self.apps = self.isaac / "apps"
        self.apps.mkdir(parents=True)
        for filename in ["init.sh", "config/fa_sim.conf", "tools/install_fasim_extensions.py",
                         *(f"exts/{name}/config/extension.toml" for name in NAMES)]:
            dest = self.root / filename
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / filename, dest)
        (self.root / ".git").mkdir()
        (self.root / "config/fa_sim.local.conf").write_text('ISAACSIM_DIR="/nonexistent"\n')
        self.kit = self.apps / "isaacsim.exp.full.newton.kit"
        self.original = (b'[dependencies] # test\r\n# "fasim.replicator.sdg" = {}\r\n'
                         b'"fasim.ros2.nodes"={ version="1" }\r\n[settings.app]\r\nvalue=true\r\n')
        self.kit.write_bytes(self.original)
        self.kit.chmod(0o640)

    def invoke(self, *args, success=True, stdin=""):
        result = subprocess.run(["bash", str(self.root / "init.sh"), *args],
                                env=dict(os.environ, ISAACSIM_DIR=str(self.isaac)),
                                input=stdin, text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode == 0, success, result.stdout + result.stderr)

    def test_fresh_check_install_repeat(self):
        self.invoke("--check-sdg", success=False)
        self.assertFalse((self.isaac / "extsUser").exists())
        self.assertEqual(self.kit.read_bytes(), self.original)
        self.invoke("--install-sdg")
        self.invoke("--check-sdg")
        for name in NAMES:
            self.assertEqual((self.isaac / "extsUser" / name).resolve(), self.root / "exts" / name)
        before = self.kit.stat()
        self.invoke(stdin="6\n")
        self.assertEqual(before.st_mtime_ns, self.kit.stat().st_mtime_ns)
        self.assertEqual(before.st_mode & 0o777, 0o640)
        self.assertEqual(Path(str(self.kit) + ".bak.fasim").read_bytes(), self.original)
        cfg = tomllib.loads(self.kit.read_text())
        self.assertEqual(set(cfg["dependencies"]), set(NAMES))
        self.assertEqual(cfg["dependencies"]["fasim.ros2.nodes"], {"version": "1"})
        self.assertEqual(cfg["settings"]["app"], {"value": True})
        self.assertNotIn(b"\n", self.kit.read_bytes().replace(b"\r\n", b""))

    def test_malformed_or_missing_kit_does_not_modify_others(self):
        other = self.apps / "isaacsim.exp.full.kit"
        for content in ["[settings]\n", "[dependencies]\nbad=[", "[dependencies]\n[dependencies]\n"]:
            other.write_text(content)
            self.invoke("--install-sdg", success=False)
            self.assertFalse((self.isaac / "extsUser").exists())
            self.assertEqual(self.kit.read_bytes(), self.original)
        other.unlink()
        self.kit.unlink()
        self.invoke("--install-sdg", success=False)

    def test_protect_existing_directory_and_wrong_link(self):
        dest = self.isaac / "extsUser" / NAMES[-1]
        dest.mkdir(parents=True)
        self.invoke("--install-sdg", success=False)
        self.assertFalse(dest.is_symlink())
        dest.rmdir()
        dest.symlink_to(self.root)
        self.invoke("--install-sdg", success=False)
        self.assertEqual(dest.resolve(), self.root)
        self.assertEqual(self.kit.read_bytes(), self.original)

    def test_missing_manifest_and_conflicting_flags(self):
        self.invoke("--install-sdg", "--update", success=False)
        self.invoke("--check-sdg", "--install-sdg", success=False)
        (self.root / "exts" / NAMES[-1] / "config/extension.toml").unlink()
        self.invoke("--install-sdg", success=False)
        self.assertFalse((self.isaac / "extsUser").exists())
