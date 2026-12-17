"""Shared configuration must preserve shell quoting and environment overrides."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

SOURCE = Path(__file__).resolve().parents[1] / 'exts/fasim.replicator.sdg/scripts/local_paths.py'
spec = importlib.util.spec_from_file_location('sdg_local_paths', SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_saved_paths_roundtrip_and_environment_override(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(module, 'PROFILE', tmp_path / 'config.json')
    odd_path = str(tmp_path / "spaces ' and $(touch unexpected)")
    monkeypatch.setattr(sys, 'argv', ['configure', '--data-root', odd_path])
    module.main()
    capsys.readouterr()
    assert json.loads(module.PROFILE.read_text())['FASIM_SDG_DATA'] == odd_path
    assert not Path(odd_path).exists()
    monkeypatch.delenv('FASIM_SDG_DATA', raising=False)
    monkeypatch.setattr(sys, 'argv', ['configure', '--shell'])
    module.main()
    shell = capsys.readouterr().out
    result = subprocess.check_output(['bash', '-c', shell + '\nprintf %s "$FASIM_SDG_DATA"'], text=True)
    assert result == odd_path
    monkeypatch.setenv('FASIM_SDG_DATA', '/explicit')
    module.main()
    assert capsys.readouterr().out == ''


def test_invalid_profile_fails(tmp_path, monkeypatch):
    import pytest
    profile = tmp_path / 'config.json'
    profile.write_text('{"PATH": "/bad"}')
    monkeypatch.setattr(module, 'PROFILE', profile)
    monkeypatch.setattr(sys, 'argv', ['configure', '--shell'])
    with pytest.raises(SystemExit):
        module.main()
