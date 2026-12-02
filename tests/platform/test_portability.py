"""Clean-install portability, cross-platform Webots resolution, and modular packaging tests."""

from __future__ import annotations

import ast
import importlib.util
from pathlib import Path
import sys

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 fallback (installed with pytest)
    import tomli as tomllib  # type: ignore[no-redef]

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.comparison.plot_webots_optuna_before_after import (
    _load_canonical_all6,
    _load_sweep_bundle,
)
from self_balancing_robot.webots_env import (
    configure_webots_runtime_ini,
    discover_venv_site_packages,
    find_project_root,
    find_webots_executable,
    find_webots_root,
)


def test_find_project_root_locates_repo() -> None:
    root = find_project_root()
    assert (root / "webots" / "worlds" / "self_balancing_robot.wbt").is_file()


def test_find_webots_root_cross_platform_layouts(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("WEBOTS_EXECUTABLE", raising=False)
    monkeypatch.delenv("WEBOTS_HOME", raising=False)

    # Windows layout: <root>/msys64/mingw64/bin/webots.exe
    win_root = tmp_path / "win_webots"
    (win_root / "lib" / "controller").mkdir(parents=True)
    win_exe = win_root / "msys64" / "mingw64" / "bin" / "webots.exe"
    win_exe.parent.mkdir(parents=True)
    win_exe.write_text("", encoding="utf-8")
    assert find_webots_root(win_exe) == win_root.resolve()

    # Linux tarball/apt layout: <root>/webots
    linux_root = tmp_path / "linux_webots"
    (linux_root / "lib" / "controller").mkdir(parents=True)
    linux_exe = linux_root / "webots"
    linux_exe.write_text("", encoding="utf-8")
    assert find_webots_root(linux_exe) == linux_root.resolve()

    # macOS bundle layout: <root>/Contents/MacOS/webots
    mac_root = tmp_path / "Webots.app" / "Contents"
    (mac_root / "lib" / "controller").mkdir(parents=True)
    mac_exe = mac_root / "MacOS" / "webots"
    mac_exe.parent.mkdir(parents=True)
    mac_exe.write_text("", encoding="utf-8")
    assert find_webots_root(mac_exe) == mac_root.resolve()

    # WEBOTS_HOME env var fallback
    monkeypatch.setenv("WEBOTS_HOME", str(linux_root))
    assert find_webots_root() == linux_root


def test_find_webots_executable_env_file_and_dir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("WEBOTS_EXECUTABLE", raising=False)
    monkeypatch.delenv("WEBOTS_HOME", raising=False)

    custom_exe = tmp_path / "custom_webots" / "webots"
    custom_exe.parent.mkdir(parents=True)
    custom_exe.write_text("", encoding="utf-8")

    monkeypatch.setenv("WEBOTS_EXECUTABLE", str(custom_exe))
    assert find_webots_executable() == str(custom_exe)

    monkeypatch.delenv("WEBOTS_EXECUTABLE", raising=False)
    home_dir = tmp_path / "webots_home"
    win_exe = home_dir / "msys64" / "mingw64" / "bin" / "webots.exe"
    win_exe.parent.mkdir(parents=True)
    win_exe.write_text("", encoding="utf-8")
    monkeypatch.setenv("WEBOTS_HOME", str(home_dir))
    assert find_webots_executable() == str(win_exe)


def test_configure_webots_runtime_ini_writes_forward_slash_and_utf8(tmp_path: Path) -> None:
    for ctrl in ("ir_beacon", "webots_self_balancing_robot"):
        (tmp_path / "webots" / "controllers" / ctrl).mkdir(parents=True)
    fake_py = tmp_path / "venv" / "Scripts" / "python.exe"
    fake_py.parent.mkdir(parents=True)
    fake_py.write_text("", encoding="utf-8")

    written = configure_webots_runtime_ini(project_root=tmp_path, python_executable=fake_py)
    assert len(written) == 2
    for ini_path in written:
        text = ini_path.read_text(encoding="utf-8")
        assert f"COMMAND = {fake_py.resolve().as_posix()}" in text
        assert "PYTHONUNBUFFERED = 1" in text
        assert "PYTHONDONTWRITEBYTECODE = 1" in text
        assert "PYTHONUTF8 = 1" in text
        assert "\\" not in text.splitlines()[1]


def test_discover_venv_site_packages_windows_and_posix(tmp_path: Path) -> None:
    win_site = tmp_path / "venv" / "Lib" / "site-packages"
    posix_site = tmp_path / ".venv" / "lib" / "python3.12" / "site-packages"
    win_site.mkdir(parents=True)
    posix_site.mkdir(parents=True)

    found = discover_venv_site_packages(tmp_path)
    assert win_site in found
    assert posix_site in found


def test_core_package_has_zero_third_party_imports() -> None:
    stdlib = set(sys.stdlib_module_names)
    third_party: dict[str, set[str]] = {}
    for py_file in sorted((ROOT / "self_balancing_robot").rglob("*.py")):
        tree = ast.parse(py_file.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    mod = alias.name.split(".")[0]
                    if mod not in stdlib and mod != "self_balancing_robot":
                        third_party.setdefault(py_file.name, set()).add(mod)
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                mod = node.module.split(".")[0]
                if mod not in stdlib and mod != "self_balancing_robot":
                    third_party.setdefault(py_file.name, set()).add(mod)
    assert third_party == {}


def test_pyproject_modular_optional_dependencies() -> None:
    data = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    project = data["project"]
    assert project["dependencies"] == []
    extras = project["optional-dependencies"]
    for group in ("analysis", "optuna", "test", "firmware", "all"):
        assert group in extras and len(extras[group]) > 0


def test_simulation_runner_does_not_depend_on_tests_package() -> None:
    src = (ROOT / "analysis" / "controllers" / "pid" / "simulation_runner.py").read_text(encoding="utf-8")
    assert "test_simulation_pid" not in src
    assert "tests/webots" not in src
    assert "self_balancing_robot.webots_env" in src


def test_optuna_plotter_raises_actionable_error_when_logs_missing(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError, match="run_optuna_pipeline.py"):
        _load_sweep_bundle(tmp_path / "missing_sweep")
    with pytest.raises(FileNotFoundError, match="run_optuna_pipeline.py"):
        _load_canonical_all6(tmp_path / "missing_canonical")


def test_build_firmware_parser() -> None:
    spec = importlib.util.spec_from_file_location("build_firmware", ROOT / "esp32" / "build_firmware.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    args = mod.build_parser().parse_args(["--target", "all", "--action", "build"])
    assert args.target == "all"
    assert args.action == "build"
