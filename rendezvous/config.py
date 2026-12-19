"""Scenario loading and the orbit constants derived from it."""
from pathlib import Path

import numpy as np
import yaml

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "configs" / "scenario.yaml"


def load_scenario(path: Path = DEFAULT_PATH) -> dict:
    return yaml.safe_load(Path(path).read_text())


def target_radius(cfg: dict) -> float:
    return cfg["constants"]["earth_radius_m"] + cfg["target"]["altitude_m"]


def mean_motion(cfg: dict) -> float:
    return float(np.sqrt(cfg["constants"]["mu_m3_s2"] / target_radius(cfg) ** 3))
