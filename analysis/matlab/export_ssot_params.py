#!/usr/bin/env python3
"""
================================================================================
MODUL: SSOT PARAMETRE DISA AKTARICISI (PYTHON -> MATLAB)
================================================================================
self_balancing_robot.config.CONFIG ve design_lqi.PlantParameters icindeki tum
mekanik, kontrol (PID/LQI/DOB/Turn), motor, sensor fuzyonu ve IR homing
parametrelerini tek kaynak (SSOT) olarak analysis/matlab/ssot_params.json
dosyasina aktarir.
================================================================================
"""

from dataclasses import asdict
import json
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from analysis.controllers.lqi.design_lqi import (  # noqa: E402
    PlantParameters,
    build_continuous_model,
    discretize_zoh,
)
from self_balancing_robot.config import CONFIG  # noqa: E402


def export_ssot_params(output_path: Path | None = None) -> Path:
    """CONFIG ve PlantParameters agacini JSON formatinda disari aktarir."""
    if output_path is None:
        output_path = Path(__file__).resolve().parent / "ssot_params.json"

    plant = PlantParameters()
    a_c, b_c = build_continuous_model(plant)
    a_d, b_d = discretize_zoh(a_c, b_c, plant.dt)

    payload = {
        "schema_version": "1.0",
        "source": "self_balancing_robot/config.py + analysis/controllers/lqi/design_lqi.py",
        "mechanics": asdict(CONFIG.mechanics),
        "control": asdict(CONFIG.control),
        "motor": asdict(CONFIG.motor),
        "fusion": asdict(CONFIG.fusion),
        "homing": asdict(CONFIG.homing),
        "plant": {
            **asdict(plant),
            "A_c": a_c.tolist(),
            "B_c": b_c.tolist(),
            "A_d": a_d.tolist(),
            "B_d": b_d.tolist(),
        },
    }

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return output_path


def main() -> None:
    out_path = export_ssot_params()
    print(f"SSOT parameters exported to: {out_path}")


if __name__ == "__main__":
    main()
