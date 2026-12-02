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
        for now in (99, 281):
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


class TestModuleHealth(unittest.TestCase):
    def test_measured_frame(self):
        self.assertEqual(decode_cac(bytes.fromhex('00ec3771dd082a36')),
                         {'cac_min_ah':181.1,'cac_avg_ah':202.8,'cac_max_ah':226.9,'cac_spread_ah':45.8})

    def test_voltage_coverage_and_missing_sources(self):
        from nap_bms_cac import module_health
        state={'bms':{'bricks':[3700.0]*96}, '_assistant_battery_stamps':{
            'brick_'+str(i):{'mono':100} for i in range(96)}}
        state['bms']['bricks'][54]=3600
        groups=module_health(state,102,1002)
        self.assertEqual(len(groups),16)
        self.assertEqual(groups[9]['series_voltage_v'],22.1)
        self.assertEqual(groups[9]['weakest_voltage_brick_index'],54)
        self.assertEqual(groups[9]['voltage_observed_at_oldest'],1000)
        self.assertIsNone(groups[9]['limiting_cac_ah'])
        self.assertFalse(groups[9]['physical_mapping_verified'])
        for g in module_health(state,106,1006):
            self.assertEqual(g['voltage_coverage'],0)
            self.assertIsNone(g['series_voltage_v'])
        del state['_assistant_battery_stamps']['brick_55']
        self.assertIsNone(module_health(state,102,1002)[9]['series_voltage_v'])
        state['bms']['bricks'][0]=float('nan')
        self.assertEqual(module_health(state,102,1002)[0]['voltage_coverage'],5)

if __name__ == "__main__":
    unittest.main()
