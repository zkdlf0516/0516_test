from __future__ import annotations


PLC_SCALE = 100.0


def scale_delta_mm(value_mm: float) -> int:
    """Convert a millimeter value to the PLC short field scale."""
    return int(round(value_mm * PLC_SCALE))


def scale_angle_deg(value_deg: float) -> int:
    """Convert a degree value to the PLC short field scale."""
    return int(round(value_deg * PLC_SCALE))


def failure_plc_fields(
    *,
    check_valve: int = 0,
    reached_goal: int = 2,
    active_vision: int = 2,
) -> dict[str, int]:
    """Return PLC fields for a no-motion failure response."""
    return {
        "check_valve": int(check_valve),
        "reached_goal": int(reached_goal),
        "delta_x": 0,
        "delta_y": 0,
        "delta_z": 0,
        "roll_rx": 0,
        "pitch_ry": 0,
        "yaw_rz": 0,
        "active_vision": int(active_vision),
    }
