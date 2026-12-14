"""Paths, constants and file helpers shared by the tests."""

import re
from pathlib import Path
from typing import Any

import numpy as np

from acs5_aero.export import SCALARS, TABLES
from acs5_aero.rocket import FinSet

AERO_DIR = Path(__file__).parent.parent
DATA_DIR = Path(__file__).parent / "data"
MINIMAL = DATA_DIR / "minimal.toml"
NOMINAL = AERO_DIR / "rockets/nominal.toml"
K360 = AERO_DIR / "motors/Cesaroni_1281K360.eng"


def fin_set(root: float, tip: float, span: float, x_le: float = 1.7, count: int = 4) -> FinSet:
    """Unswept trapezoidal fin set, 3 mm thick, rounded leading edge."""
    return FinSet(
        count=count,
        root_chord_m=root,
        tip_chord_m=tip,
        span_m=span,
        sweep_m=0.0,
        thickness_m=0.003,
        x_root_le_m=x_le,
        density_kgm3=1850.0,
        leading_edge="rounded",
    )


def write_variant(src: Path, directory: Path, *replacements: tuple[str, str]) -> Path:
    """Copy a rocket file into directory with its motor path made absolute and each replacement applied once."""
    text = re.sub(
        r'^file = "(.+)"$',
        lambda m: f'file = "{(src.parent / m.group(1)).resolve()}"',
        src.read_text(),
        count=1,
        flags=re.MULTILINE,
    )
    for old, new in replacements:
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    out = directory / "rocket.toml"
    out.write_text(text)
    return out


def read_aero(path: Path) -> dict[str, Any]:
    """Scalars and tables (column name -> array) of a .aero file written by write_aero; no validation."""
    lines = iter(path.read_text().splitlines()[1:])
    result: dict[str, Any] = {}
    for key in SCALARS:
        _, value = next(lines).split(" ")
        result[key] = value if key == "name" else float(value)
    for name, columns in TABLES:
        rows = int(next(lines).split(" ")[2])
        next(lines)
        data = np.array([[float(x) for x in next(lines).split(" ")] for _ in range(rows)])
        next(lines)
        result[name] = {c: data[:, j] for j, c in enumerate(columns)}
    return result
