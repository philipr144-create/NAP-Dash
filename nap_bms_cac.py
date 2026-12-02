"""Passive legacy Model S CAC summary decoding (CAN 0x7E2, page 0).

Layout reference: Battery-Emulator TESLA-LEGACY-BATTERY.cpp, page 0.
No CAN transmission, diagnostic requests, or synthetic CAC estimates.
"""
import math

CAC_KEYS = ("cac_min_ah", "cac_avg_ah", "cac_max_ah", "cac_spread_ah", "cac_observed_at")
CAC_MAX_AGE_S = 30.0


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
