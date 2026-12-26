"""Scoring of Monte Carlo flights (STATUS item 9)."""
import numpy as np

from rendezvous.closed_loop import Flight

# metric name -> key of its limit in cfg["monte_carlo"]["success"]
CRITERIA = {
    "position_error_m": "max_position_error_m",
    "speed_m_s": "max_speed_m_s",
    "cone_violation_m": "max_cone_violation_m",
    "delta_v_m_s": "max_delta_v_m_s",
}


def metrics(flight: Flight) -> dict:
    return {
        "position_error_m": flight.end_miss,
        "speed_m_s": flight.end_speed,
        "cone_violation_m": float(flight.cone_violation.max()),
        "delta_v_m_s": flight.delta_v,
    }


def passes(values: dict, limits: dict) -> dict:
    """Which criteria are met. A NaN (a flight that did not finish) meets none."""
    return {name: bool(values[name] <= limits[key]) for name, key in CRITERIA.items()}


def wilson_interval(successes: int, runs: int, z: float = 1.96) -> tuple[float, float]:
    """95 % confidence interval of a success probability estimated from runs trials."""
    p = successes / runs
    centre = (p + z**2 / (2 * runs)) / (1 + z**2 / runs)
    half = z * np.sqrt(p * (1 - p) / runs + z**2 / (4 * runs**2)) / (1 + z**2 / runs)
    return max(centre - half, 0.0), min(centre + half, 1.0)
