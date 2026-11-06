import json
import math
import os
import tempfile
import time
import unittest
from pathlib import Path

from server.phone_navigation import tesla_gps_assist
from server.phone_navigation.tesla_gps_assist import (
    dead_reckon_position, select_fix, set_enabled, enabled
)

class TestTeslaGPSAssist(unittest.TestCase):

    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.snap_path = Path(self.temp_dir.name) / 'tesla_gps_assist.json'
        self.toggle_path = Path(self.temp_dir.name) / 'nap_tesla_gps_assist'
        self.old_toggle = tesla_gps_assist.TOGGLE
        tesla_gps_assist.TOGGLE = self.toggle_path
        set_enabled(True)
        
    def tearDown(self):
        tesla_gps_assist.TOGGLE = self.old_toggle
        self.temp_dir.cleanup()

    def write_sample(self, lat, lon, heading, speed, frame_mono, hdop=1.0):
        boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        data = {
            'boot_id': boot_id,
            'position': {'point': [lon, lat], 'mono': frame_mono},
            'motion': {'heading_deg': heading, 'speed_mps': speed, 'hdop': hdop, 'mono': frame_mono, 'nmea_missing': False}
        }
        self.snap_path.write_text(json.dumps(data))

    def test_dead_reckon_straight_line(self):
        # 30 m/s heading 0 deg (North), dt = 1.0s, yaw_rate = 0.0
        lat0, lon0 = 37.0, -92.0
        v = 30.0
        dt = 1.0
        lat_dr, lon_dr, heading_dr, dist_m = dead_reckon_position(lat0, lon0, 0.0, v, 0.0, dt)
        
        self.assertAlmostEqual(dist_m, 30.0, delta=0.01)
        self.assertEqual(heading_dr, 0.0)
        # Shift North: 30m / 111195 ~ 0.0002698 deg
        self.assertAlmostEqual(lat_dr - lat0, 30.0 / 111195.0, delta=1e-7)
        self.assertEqual(lon_dr, lon0)

    def test_dead_reckon_stationary(self):
        # When car is stopped (v = 0.0), displacement must be 0
        lat0, lon0 = 37.0, -92.0
        lat_dr, lon_dr, heading_dr, dist_m = dead_reckon_position(lat0, lon0, 45.0, 0.0, 0.0, 1.5)
        self.assertEqual(dist_m, 0.0)
        self.assertEqual(lat_dr, lat0)
        self.assertEqual(lon_dr, lon0)

    def test_dead_reckon_turn_arc(self):
        # 10 m/s, yaw rate = 0.2 rad/s (~11.5 deg/s), dt = 1.0s, initial heading 90 deg (East)
        lat0, lon0 = 37.0, -92.0
        v = 10.0
        omega = 0.2
        dt = 1.0
        lat_dr, lon_dr, heading_dr, dist_m = dead_reckon_position(lat0, lon0, 90.0, v, omega, dt)
        
        # Arc radius R = v / omega = 50m
        # Chord distance = 2 * R * sin(omega * dt / 2) = 100 * sin(0.1) ~ 9.983m
        self.assertAlmostEqual(dist_m, 9.983, delta=0.05)
        self.assertAlmostEqual(heading_dr, (90.0 + math.degrees(0.2)) % 360.0, delta=0.01)

    def test_confidence_check_dr_success(self):
        now = 1000.0
        # Frame arrived 0.2s ago
        self.write_sample(37.861, -92.409, 0.0, 15.0, now - 0.2)
        
        from server.phone_navigation import tesla_gps_assist
        old_snap = tesla_gps_assist.SNAPSHOT
        try:
            tesla_gps_assist.SNAPSHOT = self.snap_path
            comma_fix = {'point': [-92.409, 37.8612], 'accuracy_m': 8.0, 'mono': now - 0.1}
            fix = select_fix(now, route=None, progress=0, comma_fix=comma_fix, wheel_speed=15.0, yaw_rate=0.0)
            
            self.assertIsNotNone(fix)
            self.assertEqual(fix['source'], 'tesla-can-dr')
            self.assertGreater(fix['dr_offset_m'], 15.0)  # Extrapolated ~ (1.05 + 0.2) * 15m = 18.75m
            self.assertAlmostEqual(fix['dr_offset_m'], 18.75, delta=1.5)
            self.assertEqual(fix['accuracy_source'], 'corroborated_comma_gps')
        finally:
            tesla_gps_assist.SNAPSHOT = old_snap

    def test_fallback_when_disabled(self):
        set_enabled(False)
        comma_fix = {'point': [-92.409, 37.8612], 'accuracy_m': 8.0, 'source': 'comma'}
        fix = select_fix(100.0, route=None, progress=0, comma_fix=comma_fix, wheel_speed=15.0)
        self.assertEqual(fix, comma_fix)

    def test_fallback_on_extreme_sensor_divergence(self):
        # If Tesla GPS jumps 500m away (e.g. tunnel exit jump) while Comma GPS is reliable, fallback to Comma
        now = 2000.0
        self.write_sample(37.865, -92.409, 0.0, 15.0, now - 0.1) # ~450m away from comma
        
        from server.phone_navigation import tesla_gps_assist
        old_snap = tesla_gps_assist.SNAPSHOT
        try:
            tesla_gps_assist.SNAPSHOT = self.snap_path
            comma_fix = {'point': [-92.409, 37.8610], 'accuracy_m': 5.0, 'mono': now}
            fix = select_fix(now, route=None, progress=0, comma_fix=comma_fix, wheel_speed=15.0)
            
            # Must fall back to Comma fix because separation > 45m
            self.assertEqual(fix, comma_fix)
        finally:
            tesla_gps_assist.SNAPSHOT = old_snap

if __name__ == '__main__':
    unittest.main()
