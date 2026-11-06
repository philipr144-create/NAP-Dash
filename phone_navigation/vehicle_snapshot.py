"""Share telemetry's vehicle samples without allocating more msgq readers."""
import math
import threading
import time

_lock = threading.Lock()
_samples = {}


def publish(sm):
    """Called only by telemetry's subscriber thread; copy plain values."""
    samples = {}
    for service in ('carState', 'carControl', 'livePose'):
        if (not sm.seen.get(service, False) or not sm.valid.get(service, False)
                or not sm.alive.get(service, False)):
            continue
        message = sm[service]
        sample = {'mono': sm.logMonoTime[service] / 1e9}
        if service == 'carState':
            sample.update(speed=float(message.vEgo), raw_speed=float(message.vEgoRaw),
                          gear=str(message.gearShifter), can_valid=bool(message.canValid),
                          cruise_enabled=bool(message.cruiseState.enabled),
                          steering_angle_deg=float(message.steeringAngleDeg),
                          yaw_rate=float(message.yawRate) if hasattr(message, 'yawRate') else 0.0)
        elif service == 'carControl':
            sample.update(enabled=bool(message.enabled), lat_active=bool(message.latActive),
                          long_active=bool(message.longActive))
        elif service == 'livePose':
            sample.update(yaw_rate=float(message.angularVelocityDevice.z))
        samples[service] = sample
    with _lock:
        _samples.clear()
        _samples.update(samples)


def _fresh(now):
    with _lock:
        return {name: sample.copy() for name, sample in _samples.items()
                if 0 <= now - sample['mono'] < .25}


def wheel_speed(now=None):
    samples = _fresh(time.monotonic() if now is None else now)
    speed = samples.get('carState', {}).get('speed')
    return speed if speed is not None and math.isfinite(speed) and 0 <= speed <= 45 else None


def yaw_rate(now=None):
    samples = _fresh(time.monotonic() if now is None else now)
    # 1. Prefer livePose IMU gyro
    lp_yaw = samples.get('livePose', {}).get('yaw_rate')
    if lp_yaw is not None and math.isfinite(lp_yaw):
        return lp_yaw
    # 2. Check carState yawRate if non-zero
    cs = samples.get('carState', {})
    cs_yaw = cs.get('yaw_rate')
    if cs_yaw is not None and math.isfinite(cs_yaw) and abs(cs_yaw) > 1e-4:
        return cs_yaw
    # 3. Kinematic bicycle model fallback from steering angle
    speed = cs.get('speed')
    steer_deg = cs.get('steering_angle_deg')
    if speed is not None and steer_deg is not None and math.isfinite(speed) and math.isfinite(steer_deg):
        wheel_angle_rad = math.radians(steer_deg / 15.0)
        return float((speed / 2.96) * math.tan(wheel_angle_rad))
    return 0.0


def require_park(now=None):
    samples = _fresh(time.monotonic() if now is None else now)
    if not all(name in samples for name in ('carState', 'carControl')):
        raise ValueError('Wake the car and remain in Park to enable this setting.')
    cs, cc = samples['carState'], samples['carControl']
    if (cs['gear'] != 'park' or not cs['can_valid']
            or not abs(cs['speed']) <= .05 or not abs(cs['raw_speed']) <= .05
            or cc['enabled'] or cc['lat_active'] or cc['long_active'] or cs['cruise_enabled']):
        raise ValueError('Park and disengage all controls to enable this setting.')


def motion_sample(now=None):
    """Plain source-stamped wheel data for the observation-only estimator."""
    samples = _fresh(time.monotonic() if now is None else now)
    return samples.get('carState')
