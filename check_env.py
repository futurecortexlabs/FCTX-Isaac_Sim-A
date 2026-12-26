"""Check local prerequisites for FCTX-Isaac_Sim-A.

Stdlib only - runs without launching Isaac Sim.
"""

from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent


def _status(level: str, label: str, detail: str) -> None:
    print(f"[{level:<4}] {label}: {detail}")


def _find_isaac_root() -> Path | None:
    candidates: list[Path] = []
    for var in ("ISAAC_PATH", "ISAACSIM_PATH"):
        val = os.environ.get(var, "").strip()
        if val:
            candidates.append(Path(val))

    exe = Path(sys.executable).resolve()
    for parent in exe.parents:
        if (parent / "extscache").is_dir():
            candidates.append(parent)
            break

    candidates.extend([Path(r"C:\isaacsim"), Path.home() / "isaacsim"])

    for pkg_root in (
        Path.home() / "AppData" / "Local" / "ov" / "pkg",
        Path.home() / ".local" / "share" / "ov" / "pkg",
    ):
        if pkg_root.is_dir():
            candidates.extend(sorted(pkg_root.glob("isaac*"), reverse=True))

    launcher = "python.bat" if os.name == "nt" else "python.sh"
    for cand in candidates:
        if (cand / launcher).is_file() or (cand / "extscache").is_dir():
            return cand
    return None


def main() -> int:
    print(f"Python: {sys.version.splitlines()[0]} ({sys.executable})")
    ok = True

    for name in ("build_process_cell_usd.py", "run_pick_and_place.py", "inspection_pick_place_cell.usd"):
        path = REPO_ROOT / name
        if path.is_file():
            _status("OK", name, f"{path.stat().st_size:,} bytes")
        else:
            ok = False
            hint = " (run build_process_cell_usd.py)" if name.endswith(".usd") else ""
            _status("NG", name, f"missing at {path}{hint}")

    isaac_root = _find_isaac_root()
    isaac_importable = importlib.util.find_spec("isaacsim") is not None

    if isaac_root is not None:
        ver_file = isaac_root / "VERSION"
        ver = ver_file.read_text(encoding="utf-8", errors="replace").strip() if ver_file.is_file() else "unknown"
        _status("OK", "Isaac Sim", f"{isaac_root} (VERSION: {ver})")
    elif isaac_importable:
        _status("OK", "Isaac Sim", "importable via current Python environment")
    else:
        ok = False
        _status("NG", "Isaac Sim", "not found (set ISAAC_PATH to your Isaac Sim folder)")

    if ok:
        cmd = ".\\run.bat" if os.name == "nt" else "./run.sh"
        print(f"\nReady! Run: {cmd}")
        return 0
    print("\nSome checks failed. Fix the [NG] items above and re-run check_env.py.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
