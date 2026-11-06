"""Select fresh Tesla GPS for route tracking with timestamp-aware dead-reckoning and comma fallback."""
import math
import json
from pathlib import Path

TOGGLE = Path('/data/nap_tesla_gps_assist')
SNAPSHOT = Path('/dev/shm/tesla_gps_assist.json')
BOOT = Path('/proc/sys/kernel/random/boot_id')

# Hardware MCU buffer latency calibrated across driving logs (1.05s)
MCU_HARDWARE_LATENCY_S = 1.05


def read_fix(now, path=None):
    if path is None:
        path = SNAPSHOT
    try:
        with path.open() as stream:
            sample = json.loads(stream.read(2048))
        if sample['boot_id'] != BOOT.read_text().strip():
            return None
        position, motion = sample['position'], sample['motion']
        lon, lat = position['point']
        if not (0 <= now - position['mono'] <= 1.5 and 0 <= now - motion['mono'] <= 1.5
                and -180 <= lon <= 180 and -90 <= lat <= 90 and (lon or lat)
                and 0 < motion.get('hdop', 1.0) <= 3.5 and not motion.get('nmea_missing', False)
                and 0 <= motion.get('speed_mps', 0.0) <= 100 and 0 <= motion.get('heading_deg', 0.0) < 360):
            return None
        return position, motion
    except (OSError, ValueError, KeyError, TypeError, RecursionError):
        return None


def enabled():
    return TOGGLE.is_file()


def set_enabled(value):
    if value:
        TOGGLE.touch(mode=0o600)
    else:
        TOGGLE.unlink(missing_ok=True)


def dead_reckon_position(lat0, lon0, heading_deg, v, omega, dt):
    """
    Project (lat0, lon0) forward along heading_deg with speed v and yaw_rate omega over dt.
    Returns (extrapolated_lat, extrapolated_lon, final_heading_deg, total_dist_m).
    """
    if v < 0.3 or dt <= 0.0 or not math.isfinite(v) or not math.isfinite(dt):
        return lat0, lon0, heading_deg, 0.0

    theta0 = math.radians(heading_deg)
    # Sanity clamp yaw rate to [-1.2, 1.2] rad/s (~70 deg/s)
    if omega is not None and math.isfinite(omega):
        omega = max(-1.2, min(1.2, float(omega)))
    else:
        omega = 0.0

    if abs(omega) < 1e-4:
        dN = v * dt * math.cos(theta0)
        dE = v * dt * math.sin(theta0)
        final_heading = heading_deg
    else:
        dN = (v / omega) * (math.sin(theta0 + omega * dt) - math.sin(theta0))
        dE = -(v / omega) * (math.cos(theta0 + omega * dt) - math.cos(theta0))
        final_heading = (heading_deg + math.degrees(omega * dt)) % 360.0

    dist_m = math.hypot(dN, dE)
    cos_lat = math.cos(math.radians(lat0))
    if abs(cos_lat) < 1e-6:
        cos_lat = 1e-6
    dlat = dN / 111195.0
    dlon = dE / (111195.0 * cos_lat)

    lat_dr = lat0 + dlat
    lon_dr = lon0 + dlon
    return lat_dr, lon_dr, final_heading, dist_m


def select_fix(now, route, progress, comma_fix, wheel_speed, yaw_rate=None):
    """
    Select Tesla GPS as primary source, applying timestamp-aware dead reckoning
    with confidence checks and robust fallback behavior.
    """
    if not enabled():
        return comma_fix
    sample = read_fix(now)
    if sample is None:
        return comma_fix
    position, motion = sample

    # Consistency check on speed: CAN speed vs wheel speed
    can_speed = motion['speed_mps']
    eff_speed = wheel_speed if (wheel_speed is not None and math.isfinite(wheel_speed)) else can_speed
    if wheel_speed is not None and abs(can_speed - wheel_speed) > 4.0:
        # Wheel speed and CAN speed disagree significantly -> fallback
        return comma_fix

    # Frame age check
    frame_age = now - position['mono']
    if frame_age < 0.0 or frame_age > 1.5:
        return comma_fix

    # Timestamp-aware latency: MCU hardware buffer delay + time elapsed since frame arrival
    dt = MCU_HARDWARE_LATENCY_S + frame_age

    lon0, lat0 = position['point']
    heading0 = motion['heading_deg']

    # Dead reckoning projection
    dr_lat, dr_lon, dr_heading, dist_m = dead_reckon_position(
        lat0, lon0, heading0, eff_speed, yaw_rate, dt
    )

    # Confidence check 1: DR displacement cannot exceed plausible kinematic bound or 75m
    max_plausible_dist = max(10.0, 1.5 * eff_speed * dt + 5.0)
    if dist_m > max_plausible_dist or dist_m > 75.0 or not (-90 <= dr_lat <= 90 and -180 <= dr_lon <= 180):
        # DR calculation exceeded bounds -> fallback to raw Tesla fix
        dr_lat, dr_lon = lat0, lon0
        dr_heading = heading0
        source_name = 'tesla-can-raw'
    else:
        source_name = 'tesla-can-dr'

    # Confidence check 2: Cross-check with comma fix if available
    accuracy = None
    accuracy_source = 'unknown'
    tesla_hdop = motion.get('hdop', 1.0)
    tesla_acc = max(3.0, 3.5 + (tesla_hdop if math.isfinite(tesla_hdop) else 1.0) * 2.0)
    if comma_fix is not None:
        c_acc = comma_fix.get('accuracy_m')
        if (isinstance(c_acc, (int, float)) and math.isfinite(c_acc)
                and 0 < c_acc <= 35.0
                and 0 <= now - comma_fix.get('mono', now) <= 1.5):
            clon, clat = comma_fix['point']
            separation = math.hypot(111195.0 * (clon - dr_lon) * math.cos(math.radians(dr_lat)),
                                    111195.0 * (clat - dr_lat))
            # If separation is extreme (> 45m), Tesla GPS might be in tunnel / severe multipath jump
            if separation > 45.0:
                # Comma fix has sane accuracy, Tesla is 45m+ away -> fallback to Comma GPS
                return comma_fix

            # When separation is reasonable (<= 45m), Tesla GPS is corroborated.
            # Bound accuracy by Tesla HDOP and Comma agreement, never inflate beyond 12m for corroborated fixes.
            accuracy = min(12.0, max(3.0, min(c_acc, tesla_acc + separation * 0.15)))
            accuracy_source = 'corroborated_comma_gps'
        else:
            accuracy = min(12.0, tesla_acc)
            accuracy_source = 'tesla_hdop'
    else:
        accuracy = min(12.0, tesla_acc)
        accuracy_source = 'tesla_hdop'

    # Preserve heading at standstill (eff_speed < 0.5) so intersection orientation is never lost
    bearing = dr_heading if (eff_speed >= 0.5 or dr_heading is not None) else None
    return {
        'point': [dr_lon, dr_lat],
        'mono': position['mono'],
        'sample_mono': now,
        'source': source_name,
        'accuracy_m': accuracy,
        'accuracy_source': accuracy_source,
        'wheel_speed': wheel_speed,
        'speed': eff_speed,
        'bearing_deg': bearing,
        'dr_offset_m': round(dist_m, 2),
        'raw_point': [lon0, lat0],
    }
