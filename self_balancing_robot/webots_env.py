"""
================================================================================
MODUL: TASINABILIR WEBOTS & ORTAM COZUMLEYICISI (WEBOTS ENV / PORTABILITY)
================================================================================
Projeyi sifirdan farkli bir bilgisayara (Windows / Linux / macOS) klonlayip
kurarken gereken kok dizin, Webots kurulum/calistirici yolu, sanal ortam
`site-packages`, `.env` ve Webots `runtime.ini` yapilandirmalarini saf Python
standart kutuphanesiyle (0 dis bagimlilik) cozumler.
================================================================================
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import sys

WORLD_REL_PATH = Path("webots") / "worlds" / "self_balancing_robot.wbt"
DEFAULT_WEBOTS_CONTROLLERS: tuple[str, ...] = ("ir_beacon", "webots_self_balancing_robot")


def find_project_root(anchor: Path | None = None) -> Path:
    """Proje kok dizinini (webots/worlds/self_balancing_robot.wbt iceren dizin) bulur."""
    candidates: list[Path] = []
    if anchor is not None:
        a = Path(anchor).resolve()
        candidates.append(a if a.is_dir() else a.parent)
    candidates.append(Path(__file__).resolve().parent)
    candidates.append(Path.cwd().resolve())

    seen: set[Path] = set()
    for start in candidates:
        for parent in (start, *start.parents):
            if parent in seen:
                continue
            seen.add(parent)
            if (parent / WORLD_REL_PATH).is_file():
                return parent

    return Path(__file__).resolve().parents[1]


def resolve_runtime_root(anchor: Path | None = None) -> Path:
    """
    Calisma zamani log/cikti kokunu cozumler.
    Gercek bir depo icindeyse depo kokunu dondurur; editable olmayan wheel
    (`site-packages` / `dist-packages`) kurulumunda ise `Path.cwd()` kullanir.
    """
    candidates: list[Path] = []
    if anchor is not None:
        a = Path(anchor).resolve()
        candidates.append(a if a.is_dir() else a.parent)
    candidates.append(Path(__file__).resolve().parent)
    candidates.append(Path.cwd().resolve())

    seen: set[Path] = set()
    for start in candidates:
        for parent in (start, *start.parents):
            if parent in seen:
                continue
            seen.add(parent)
            if (parent / WORLD_REL_PATH).is_file() or (parent / "pyproject.toml").is_file():
                return parent

    module_parts = {p.lower() for p in Path(__file__).resolve().parts}
    if "site-packages" in module_parts or "dist-packages" in module_parts:
        return Path.cwd().resolve()
    return Path(__file__).resolve().parents[1]


def _walk_up_for_webots_root(path: Path) -> Path | None:
    """Bir calistirici/dizin yolunun ebeveynlerinde `lib/controller` iceren Webots kokunu arar."""
    resolved = path.resolve()
    start = resolved if resolved.is_dir() else resolved.parent
    for parent in (start, *start.parents):
        if (parent / "lib" / "controller").is_dir():
            return parent
    return None


def find_webots_root(executable: str | Path | None = None) -> Path:
    """WEBOTS_EXECUTABLE, WEBOTS_HOME, PATH veya IS varsayilanlarindan Webots kok dizinini bulur."""
    if executable:
        found = _walk_up_for_webots_root(Path(executable))
        if found is not None:
            return found

    env_exe = os.environ.get("WEBOTS_EXECUTABLE", "").strip()
    if env_exe:
        found = _walk_up_for_webots_root(Path(env_exe))
        if found is not None:
            return found

    env_home = os.environ.get("WEBOTS_HOME", "").strip()
    if env_home:
        home_path = Path(env_home)
        if (home_path / "lib" / "controller").is_dir() or home_path.exists():
            return home_path

    which_exe = shutil.which("webots") or shutil.which("webots.exe")
    if which_exe:
        found = _walk_up_for_webots_root(Path(which_exe))
        if found is not None:
            return found

    if sys.platform == "win32":
        return Path(r"C:\Program Files\Webots")
    if sys.platform == "darwin":
        return Path("/Applications/Webots.app/Contents")
    return Path("/usr/local/webots")


def _executable_candidates_in_home(home: Path) -> tuple[Path, ...]:
    return (
        home / "msys64" / "mingw64" / "bin" / "webots.exe",
        home / "webots.exe",
        home / "bin" / "webots",
        home / "webots",
        home / "Contents" / "MacOS" / "webots",
        home / "MacOS" / "webots",
    )


def find_webots_executable() -> str:
    """Sistemdeki Webots calistirilabilir dosyasini tasinabilir sekilde bulur."""
    for env_key in ("WEBOTS_EXECUTABLE", "WEBOTS_HOME"):
        env_val = os.environ.get(env_key, "").strip()
        if not env_val:
            continue
        p = Path(env_val)
        if p.is_file():
            return str(p)
        for sub in _executable_candidates_in_home(p):
            if sub.is_file():
                return str(sub)

    which_path = shutil.which("webots") or shutil.which("webots.exe")
    if which_path and Path(which_path).is_file():
        return which_path

    candidates = (
        Path(r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe"),
        Path(r"C:\Program Files\Webots\webots.exe"),
        Path("/usr/local/webots/webots"),
        Path("/usr/local/bin/webots"),
        Path("/usr/bin/webots"),
        Path("/snap/bin/webots"),
        Path("/Applications/Webots.app/Contents/MacOS/webots"),
    )
    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)

    raise FileNotFoundError(
        "Webots calistirilabilir dosyasi bulunamadi! "
        "WEBOTS_EXECUTABLE veya WEBOTS_HOME ortam degiskenini ayarlayin."
    )


def has_webots() -> bool:
    """Sistemde kullanilabilir bir Webots kurulumu olup olmadigini dondurur."""
    try:
        find_webots_executable()
        return True
    except FileNotFoundError:
        return False


def webots_subprocess_kwargs() -> dict[str, int]:
    """Windows uzerinde masaustunu kilitlememek icin dusuk islem onceligi bayragi dondurur."""
    if os.name == "nt":
        return {"creationflags": getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)}
    return {}


def discover_venv_site_packages(project_root: Path) -> list[Path]:
    """Proje kokundeki venv/.venv icindeki Windows ve POSIX site-packages dizinlerini bulur."""
    root = Path(project_root)
    discovered: list[Path] = []
    for venv_name in ("venv", ".venv"):
        venv_dir = root / venv_name
        win_site = venv_dir / "Lib" / "site-packages"
        if win_site.is_dir():
            discovered.append(win_site)
        posix_lib = venv_dir / "lib"
        if posix_lib.is_dir():
            for site_dir in sorted(posix_lib.glob("python*/site-packages")):
                if site_dir.is_dir():
                    discovered.append(site_dir)
    return discovered


def ensure_local_env_file(project_root: Path | None = None) -> Path | None:
    """`.env` yoksa `.env.example` dosyasindan olusturur; mevcutsa korur."""
    root = find_project_root(project_root) if project_root is None else Path(project_root).resolve()
    env_path = root / ".env"
    if env_path.is_file():
        return env_path
    example_path = root / ".env.example"
    if example_path.is_file():
        shutil.copyfile(example_path, env_path)
        return env_path
    return None


def configure_webots_runtime_ini(
    project_root: Path | None = None,
    python_executable: str | Path | None = None,
    controllers: tuple[str, ...] = DEFAULT_WEBOTS_CONTROLLERS,
) -> list[Path]:
    """Webots kontrolculeri icin yerel mutlak Python yoluna gore `runtime.ini` dosyalarini uretir."""
    root = find_project_root(project_root) if project_root is None else Path(project_root).resolve()
    py_path = Path(python_executable) if python_executable is not None else Path(sys.executable)
    py_posix = py_path.absolute().as_posix()

    content = (
        "[python]\n"
        f"COMMAND = {py_posix}\n\n"
        "[environment variables]\n"
        "PYTHONUNBUFFERED = 1\n"
        "PYTHONDONTWRITEBYTECODE = 1\n"
        "PYTHONUTF8 = 1\n"
    )

    written: list[Path] = []
    for ctrl in controllers:
        ctrl_dir = root / "webots" / "controllers" / ctrl
        if ctrl_dir.is_dir():
            ini_path = ctrl_dir / "runtime.ini"
            with ini_path.open("w", encoding="utf-8", newline="\n") as f:
                f.write(content)
            written.append(ini_path)
    return written
