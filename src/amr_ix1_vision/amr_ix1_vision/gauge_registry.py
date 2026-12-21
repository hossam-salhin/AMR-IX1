"""Gauge registry loader, startup validator, and per-reading sanity checker."""

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import math
import sys
import yaml


REQUIRED_FIELDS = (
    "gauge_id",
    "type",
    "min_angle_deg",
    "max_angle_deg",
    "min_value",
    "max_value",
    "unit",
    "alarm_low",
    "alarm_high",
    "max_delta",
)

ALLOWED_TYPES = {"analog_dial", "digital_display"}


def _is_finite_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def load_and_validate_registry(
    registry_path: str,
    waypoints_path: Optional[str] = None,
) -> Dict[str, Dict[str, Any]]:
    """Load gauge registry YAML, validate schema/limits, and cross-check stations."""
    reg_file = Path(registry_path).expanduser()
    if not reg_file.is_file():
        raise FileNotFoundError(f"Gauge registry not found: {reg_file}")

    with reg_file.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    if not isinstance(data, dict) or not isinstance(data.get("gauges"), dict):
        raise ValueError("Gauge registry YAML must contain a top-level 'gauges' mapping.")

    known_stations = None
    if waypoints_path:
        wp_file = Path(waypoints_path).expanduser()
        if not wp_file.is_file():
            raise FileNotFoundError(f"Waypoints file not found for cross-check: {wp_file}")
        with wp_file.open("r", encoding="utf-8") as f:
            wp_data = yaml.safe_load(f) or {}
        if not isinstance(wp_data.get("stations"), dict):
            raise ValueError(f"Waypoints file missing 'stations' mapping: {wp_file}")
        known_stations = set(wp_data["stations"].keys())

    errors: List[str] = []
    seen_ids = set()
    registry: Dict[str, Dict[str, Any]] = {}

    for station, cfg in data["gauges"].items():
        if not isinstance(cfg, dict):
            errors.append(f"{station}: entry must be a mapping")
            continue

        if known_stations is not None and station not in known_stations:
            errors.append(f"{station}: not found in waypoints file")

        missing = [k for k in REQUIRED_FIELDS if k not in cfg]
        if missing:
            errors.append(f"{station}: missing fields {missing}")
            continue

        gauge_id = str(cfg["gauge_id"]).strip()
        if not gauge_id:
            errors.append(f"{station}: empty gauge_id")
        elif gauge_id in seen_ids:
            errors.append(f"{station}: duplicate gauge_id '{gauge_id}'")
        seen_ids.add(gauge_id)

        gtype = str(cfg["type"]).strip()
        if gtype not in ALLOWED_TYPES:
            errors.append(f"{station}: invalid type '{gtype}' (allowed: {sorted(ALLOWED_TYPES)})")

        unit = str(cfg["unit"]).strip()
        if not unit:
            errors.append(f"{station}: empty unit")

        numeric_fields = (
            "min_angle_deg", "max_angle_deg",
            "min_value", "max_value",
            "alarm_low", "alarm_high",
            "max_delta",
        )
        bad_nums = [k for k in numeric_fields if not _is_finite_number(cfg[k])]
        if bad_nums:
            errors.append(f"{station}: non-numeric fields {bad_nums}")
            continue

        min_a, max_a = float(cfg["min_angle_deg"]), float(cfg["max_angle_deg"])
        min_v, max_v = float(cfg["min_value"]), float(cfg["max_value"])
        a_low, a_high = float(cfg["alarm_low"]), float(cfg["alarm_high"])
        max_delta = float(cfg["max_delta"])

        if min_a >= max_a:
            errors.append(f"{station}: min_angle_deg ({min_a}) must be < max_angle_deg ({max_a})")
        if min_v >= max_v:
            errors.append(f"{station}: min_value ({min_v}) must be < max_value ({max_v})")
        if not (min_v <= a_low < a_high <= max_v):
            errors.append(
                f"{station}: alarm limits ({a_low}, {a_high}) must satisfy "
                f"min_value <= alarm_low < alarm_high <= max_value"
            )
        if max_delta <= 0.0:
            errors.append(f"{station}: max_delta ({max_delta}) must be > 0")

        registry[str(station)] = {
            "gauge_id": gauge_id,
            "type": gtype,
            "min_angle_deg": min_a,
            "max_angle_deg": max_a,
            "min_value": min_v,
            "max_value": max_v,
            "unit": unit,
            "alarm_low": a_low,
            "alarm_high": a_high,
            "max_delta": max_delta,
        }

    if errors:
        raise ValueError("Gauge registry validation failed:\n- " + "\n- ".join(errors))

    return registry


def check_reading_sanity(
    entry: Dict[str, Any],
    value: Any,
    prev_value: Optional[float] = None,
) -> Tuple[bool, str, bool]:
    """Validate one reading against range, delta, and alarm limits.

    Returns: (is_sane, reason, is_alarm)
    """
    if not _is_finite_number(value):
        return False, "non_numeric_value", False

    val = float(value)
    if val < entry["min_value"] or val > entry["max_value"]:
        return False, f"out_of_range({val} not in [{entry['min_value']}, {entry['max_value']}])", False

    if prev_value is not None and _is_finite_number(prev_value):
        delta = abs(val - float(prev_value))
        if delta > entry["max_delta"]:
            return False, f"jump_too_large(delta={delta:.3f} > max_delta={entry['max_delta']})", False

    is_alarm = val < entry["alarm_low"] or val > entry["alarm_high"]
    return True, ("alarm" if is_alarm else "ok"), is_alarm


if __name__ == "__main__":
    reg_path = sys.argv[1] if len(sys.argv) > 1 else "src/amr_ix1_vision/config/gauge_registry.yaml"
    wp_path = sys.argv[2] if len(sys.argv) > 2 else "src/amr_ix1_mission/config/inspection_waypoints_cell_centers.yaml"
    reg = load_and_validate_registry(reg_path, wp_path)
    print(f"REGISTRY_OK: {len(reg)} gauges validated -> {sorted(reg.keys())}")
    sample = reg["pump_1"]
    print("CHECK_OK:", check_reading_sanity(sample, 5.2, prev_value=5.0))
    print("CHECK_ALARM:", check_reading_sanity(sample, 9.1, prev_value=7.5))
    print("CHECK_RANGE:", check_reading_sanity(sample, 12.0, prev_value=5.0))
    print("CHECK_DELTA:", check_reading_sanity(sample, 9.0, prev_value=2.0))
