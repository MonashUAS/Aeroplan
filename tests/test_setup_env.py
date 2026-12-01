import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(sys.version_info < (3, 12), reason="the setup commands need Python 3.12 or newer")


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_full_setup_refuses_to_replace_other_proptimiser(monkeypatch):
    setup = load_script("setup_env")
    source = json.dumps({"dir_info": {"editable": True}, "url": "file:///local/Proptimiser"})
    monkeypatch.setattr(setup.subprocess, "run", lambda *a, **k: subprocess.CompletedProcess(a, 0, source, ""))
    with pytest.raises(RuntimeError, match="was not replaced"):
        setup.check_existing_prop(Path("/unused/python"))


def test_full_setup_accepts_pinned_proptimiser(monkeypatch):
    setup = load_script("setup_env")
    source = json.dumps({"vcs_info": {"commit_id": "fbef09c7d49286fc584fd1ebaf2713fe7244d009"}})
    monkeypatch.setattr(setup.subprocess, "run", lambda *a, **k: subprocess.CompletedProcess(a, 0, source, ""))
    setup.check_existing_prop(Path("/unused/python"))


def test_suite_reuses_existing_checkout_and_rejects_unrelated_directory(tmp_path, monkeypatch):
    suite = load_script("setup_suite")
    existing = tmp_path / "Aerolink"
    existing.mkdir()
    (existing / ".git").mkdir()
    (existing / "tools").mkdir()
    (existing / "tools" / "setup_env.py").write_text("unchanged")
    monkeypatch.setattr(suite, "run", lambda *a, **k: pytest.fail("existing checkout must not be changed"))
    assert suite.checkout(tmp_path, "Aerolink", "unused") == existing
    assert (existing / "tools" / "setup_env.py").read_text() == "unchanged"
    (tmp_path / "Proptimiser").mkdir()
    with pytest.raises(RuntimeError, match="was not changed"):
        suite.checkout(tmp_path, "Proptimiser", "unused")


def test_suite_clones_missing_checkout_without_selecting_a_branch(tmp_path, monkeypatch):
    suite = load_script("setup_suite")
    calls = []

    def clone(*args, cwd):
        calls.append((args, cwd))
        target = Path(args[-1])
        (target / "tools").mkdir(parents=True)
        (target / "tools" / "setup_env.py").write_text("")

    monkeypatch.setattr(suite, "run", clone)
    target = suite.checkout(tmp_path, "Aerolink", "https://example.test/aerolink.git")
    assert calls == [(("git", "clone", "https://example.test/aerolink.git", str(target)), tmp_path)]


def test_setup_does_not_replace_partial_environment(tmp_path, monkeypatch):
    setup = load_script("setup_env")
    venv = tmp_path / ".venv"
    venv.mkdir()
    (venv / "user-file").write_text("keep")
    monkeypatch.setattr(setup, "VENV", venv)
    with pytest.raises(RuntimeError, match="not a usable virtual environment"):
        setup.python_in_venv()
    assert (venv / "user-file").read_text() == "keep"


def test_openvsp_setup_preserves_incomplete_existing_bridge(tmp_path, monkeypatch):
    from aeroplan.openvsp import runner

    setup = load_script("setup_env")
    venv = tmp_path / "vsp-env"
    venv.mkdir()
    monkeypatch.setattr(runner, "VENV", venv)
    monkeypatch.setattr(runner, "available", lambda: False)
    monkeypatch.setattr(runner, "find_openvsp", lambda: tmp_path / "OpenVSP")
    monkeypatch.setattr(runner, "setup", lambda *a: pytest.fail("existing bridge must not be replaced"))
    with pytest.raises(RuntimeError, match="exists but is not usable"):
        setup.configure_openvsp()
