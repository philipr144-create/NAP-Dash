"""Exercise real recorder/database/API functions without device workers."""
import ast, json, math, os, queue, sqlite3, statistics, tempfile, threading, time, traceback, unittest
from pathlib import Path
from nap_bms_cac import decode_cac, fresh_cac, module_health

class Integration(unittest.TestCase):
    def test_sqlite_record_and_health_api(self):
        source=ast.parse(Path(os.environ.get('NAP_TEST_SERVER_SOURCE', str(Path(__file__).with_name('server_v21.py')))).read_text())
        names={'HistoryDatabase','SqliteStore','TelemetryRecorder','num','safe_int','pack_conditions','battery_health_report'}
        ns=dict(globals(), STOP=threading.Event())
        exec(compile(ast.Module(body=[n for n in source.body if isinstance(n,(ast.ClassDef,ast.FunctionDef)) and n.name in names],type_ignores=[]),'<server-functions>','exec'),ns)
        with tempfile.TemporaryDirectory() as tmp:
            db=ns['HistoryDatabase'](tmp);ns['HISTORY_DB']=db
            ns['BATTERY_STORE']=ns['SqliteStore'](db,'battery')
            recorder=ns['TelemetryRecorder'].__new__(ns['TelemetryRecorder'])
            recorder.health_prev=None;recorder.health_resistance=[];recorder.health_window=[]
            recorder.last_health_sample=0;recorder.last_snapshot=0
            wall=time.time(); mono=time.monotonic()
            bms=dict(decode_cac(bytes.fromhex('00ec3771dd082a36')),cac_observed_at=wall,
                     bricks=[3700.0]*96,pack_v=355.2,pack_i=0,nom_full=61.8)
            sample={'bms':bms,'_assistant_battery_stamps':{'brick_'+str(i):{'mono':mono} for i in range(96)}}
            recorder._battery_health(mono,0,0,sample)
            db.flush()
            with sqlite3.connect(db.path) as conn:
                row=json.loads(conn.execute("SELECT payload FROM history WHERE kind='battery'").fetchone()[0])
            self.assertEqual(row['cac_min_ah'],181.1)
            self.assertEqual(len(db.read('cac',10)),1)
            recorder._battery_health(mono+0.01,0,0,sample)
            db.flush()
            self.assertEqual(len(db.read('cac',10)),1)
            self.assertEqual(len(row['module_voltage']),16)
            self.assertEqual(row['module_voltage'][0][3],22.2)
            ns['STATE']=sample
            report=ns['battery_health_report']()
            self.assertEqual(len(report['module_health']),16)
            self.assertEqual(report['cac_live']['cac_max_ah'],226.9)
            bms['cac_observed_at']=wall-1000
            self.assertIsNone(ns['battery_health_report']()['cac_live'])
            self.assertEqual(row['cac_min_ah'],181.1)
            self.assertEqual(len(db.read('cac',10)),1)
            recorder._battery_health(mono+0.01,0,0,sample)
            db.flush()
            self.assertEqual(len(db.read('cac',10)),1)

if __name__=='__main__': unittest.main()

class AssistantIntegration(unittest.TestCase):
    def test_cac_freshness_and_module_access(self):
        import sys, types, importlib
        if 'server' not in sys.modules:
            package=types.ModuleType('server');package.__path__=[str(Path(__file__).parent)]
            sys.modules['server']=package
        view=importlib.import_module('server.nap_assistant_data').telemetry_view
        bms=dict(decode_cac(bytes.fromhex('00ec3771dd082a36')),cac_observed_at=1000,bricks=[3700]*96)
        state={'bms':bms,'_assistant_battery_stamps':{k:{'mono':100} for k in bms if k.startswith('cac_')}}
        state['_assistant_battery_stamps'].update({'brick_'+str(i):{'mono':199} for i in range(96)})
        current=view(state,200,1100)
        self.assertEqual(current['battery_cac']['cac_min_ah'],181.1)
        self.assertEqual(current['bms']['cac_min_ah'],181.1)
        self.assertEqual(len(current['module_health']),16)
        self.assertEqual(current['module_health'][0]['voltage_coverage'],6)
        stale=view(state,281,1181)
        self.assertIsNone(stale['battery_cac'])
        self.assertIsNone(stale['bms']['cac_min_ah'])
        self.assertIsNone(stale['module_health'][0]['series_voltage_v'])
