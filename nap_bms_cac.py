"""Passive legacy Model S CAC summary decoding (CAN 0x7E2, page 0).

Layout reference: Battery-Emulator TESLA-LEGACY-BATTERY.cpp, page 0.
No CAN transmission, diagnostic requests, or synthetic CAC estimates.
"""
import math

CAC_KEYS = ("cac_min_ah", "cac_avg_ah", "cac_max_ah", "cac_spread_ah", "cac_observed_at")
# Two passive page-0 observations were 158.004 s apart on this car.
CAC_MAX_AGE_S = 180.0


def decode_cac(data):
    if len(data) != 8 or data[0] != 0:
        return None
    bits = int.from_bytes(data, "little")
    avg, low, high = ((bits >> offset) & 0xFFF for offset in (8, 20, 32))
    if not 0 < low <= avg <= high < 0xFFF:
        return None
    return {
        "cac_min_ah": low / 10,
        "cac_avg_ah": avg / 10,
        "cac_max_ah": high / 10,
        "cac_spread_ah": (high - low) / 10,
    }


def fresh_cac(bms, now):
    """Persist only a complete, recent measurement; never fill missing CAC with zero."""
    vals = [bms.get(key) for key in CAC_KEYS]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in vals):
        return {}
    low, avg, high, spread, observed = vals
    if not (0 < low <= avg <= high < 409.5 and abs(spread - (high-low)) < 0.001
            and 0 <= now - observed <= CAC_MAX_AGE_S):
        return {}
    return dict(zip(CAC_KEYS, vals))


def module_cac(brick_cac_ah):
    """Group a verified 96-brick CAC scan in series order into 16 modules.

    Unknown or partial modules never receive a numerical capacity estimate.
    Minimum brick CAC is the limiting Ah proxy, not a measured usable capacity.
    Physical module mapping must be verified separately.
    """
    if len(brick_cac_ah) != 96:
        raise ValueError("Expected 96 brick positions")
    modules = []
    for i in range(16):
        values = brick_cac_ah[i*6:(i+1)*6]
        valid = [v for v in values if type(v) in (int, float)
                 and math.isfinite(v) and 0 < v < 409.5]
        result = {"module_series_index": i+1, "brick_indices": list(range(i*6, i*6+6)),
                  "valid_brick_count": len(valid), "limiting_cac_ah": None,
                  "avg_cac_ah": None, "max_cac_ah": None, "spread_ah": None,
                  "weakest_brick_index": None}
        if len(valid) == 6:
            low, high = min(valid), max(valid)
            result.update(limiting_cac_ah=low, avg_cac_ah=round(sum(valid)/6, 2),
                          max_cac_ah=high, spread_ah=round(high-low, 2),
                          weakest_brick_index=i*6+values.index(low))
        modules.append(result)
    return modules


def module_health(state, mono=None, wall=None):
    """Six consecutive series positions, NOT verified physical module numbers.

    CAC/temperature mapping and aligned load pairs are not established. Keep
    those fields null rather than assigning pack extrema to individual modules.
    """
    import time
    mono = time.monotonic() if mono is None else mono
    wall = time.time() if wall is None else wall
    bms = state.get('bms', {})
    stamps = state.get('_assistant_battery_stamps', {})
    bricks = bms.get('bricks', [])
    result = []
    for group in range(16):
        indices = list(range(group * 6, group * 6 + 6))
        values = []
        times = []
        for i in indices:
            value = bricks[i] if i < len(bricks) else None
            stamp = stamps.get('brick_' + str(i), {}).get('mono')
            if (type(value) in (int, float) and math.isfinite(value)
                    and 2000 < value < 5000 and type(stamp) in (int, float)
                    and math.isfinite(stamp) and 0 <= mono - stamp <= 5):
                values.append((i, value)); times.append(wall - (mono - stamp))
        complete = len(values) == 6
        low = min(values, key=lambda x: x[1]) if complete else None
        result.append({
            'module_series_index': group + 1, 'brick_indices': indices,
            'physical_mapping_verified': False,
            'voltage_coverage': len(values), 'voltage_status': 'fresh' if complete else 'missing_or_stale',
            'voltage_observed_at_oldest': min(times) if times else None,
            'voltage_observed_at_newest': max(times) if times else None,
            'series_voltage_v': round(sum(v for _, v in values)/1000, 5) if complete else None,
            'min_brick_mv': low[1] if complete else None,
            'max_brick_mv': max(v for _, v in values) if complete else None,
            'brick_spread_mv': round(max(v for _, v in values)-low[1], 3) if complete else None,
            'weakest_voltage_brick_index': low[0] if complete else None,
            'cac_status': 'unavailable_unverified_source', 'cac_coverage': 0,
            'limiting_cac_ah': None, 'avg_cac_ah': None, 'max_cac_ah': None,
            'cac_spread_ah': None, 'weakest_cac_brick_index': None,
            'cac_observed_at': None, 'temperature_c': None,
            'resistance_mohm': None, 'load_sag_v': None,
        })
    return result
