import gzip,json,unittest,zlib
from nap_dashboard_transport import compact_battery,compressed_body,GzipEvents,accepts_gzip,MODULE_COLUMNS
class TransportTest(unittest.TestCase):
 def test_lossless_and_opt_out(self):
  original=json.dumps({'precise':3.675222499999,'samples':list(range(96))*20}).encode()
  packed,zipped=compressed_body(original,'br, gzip');self.assertTrue(zipped);self.assertEqual(gzip.decompress(packed),original)
  self.assertLess(len(packed),len(original)/3)
  self.assertEqual(compressed_body(original,'gzip;q=0'),(original,False));self.assertFalse(accepts_gzip('gzip;q=invalid'))
 def test_stream_flushes_each_event_without_waiting_for_close(self):
  sender=GzipEvents();receiver=zlib.decompressobj(31)
  for seq in range(50):
   event=('data: '+json.dumps({'seq':seq,'same':list(range(96))})+'\n\n').encode()
   self.assertEqual(receiver.decompress(sender.encode(event)),event)
 def test_compact_preserves_values_and_coverage(self):
  state={'ts':123,'bms':{'bricks':[3.678901234]*96,'pack_i':-100.1234},'settings':{'follow_distance':3},'plan':{'large_unused_scene':'x'*10000}}
  groups=[{k:j for j,k in enumerate(MODULE_COLUMNS)} for _ in range(16)]
  out=compact_battery(state,groups,{'cac_min_ah':181.1});self.assertEqual(out['bms'],state['bms']);self.assertEqual(out['settings'],state['settings']);self.assertNotIn('plan',out)
  self.assertEqual([dict(zip(out['module_voltage']['columns'],row)) for row in out['module_voltage']['rows']],groups)
if __name__=='__main__':unittest.main()
