import unittest
from nap_bms_cac import decode_cac, fresh_cac, module_cac

def frame(low=1930, avg=2040, high=2270, page=0):
    return (page | avg << 8 | low << 20 | high << 32).to_bytes(8, "little")

class TestCAC(unittest.TestCase):
    def test_decode(self):
        self.assertEqual(decode_cac(frame()), {"cac_min_ah": 193.0, "cac_avg_ah": 204.0, "cac_max_ah": 227.0, "cac_spread_ah": 34.0})
    def test_bad_frames(self):
        for data in (b"", b"\xff"*8, frame(page=7), frame(low=0), frame(low=2100), frame(high=4095)):
            self.assertIsNone(decode_cac(data))
    def test_freshness(self):
        snapshot = dict(decode_cac(frame()), cac_observed_at=100)
        self.assertEqual(fresh_cac(snapshot, 125), snapshot)
        for now in (99, 131):
            self.assertEqual(fresh_cac(snapshot, now), {})
        self.assertEqual(fresh_cac({}, 100), {})
        self.assertEqual(fresh_cac(dict(snapshot, cac_spread_ah=0), 100), {})

    def test_module_cac(self):
        bricks = [210.0]*96
        bricks[54] = 185.0
        bricks[0] = None
        result = module_cac(bricks)
        self.assertEqual(len(result), 16)
        self.assertIsNone(result[0]["limiting_cac_ah"])
        self.assertEqual(result[9]["limiting_cac_ah"], 185.0)
        self.assertEqual(result[9]["weakest_brick_index"], 54)
        self.assertEqual(result[9]["spread_ah"], 25.0)
        self.assertEqual(result[15]["limiting_cac_ah"], 210.0)
        with self.assertRaises(ValueError):
            module_cac([210.0]*95)

if __name__ == "__main__":
    unittest.main()
