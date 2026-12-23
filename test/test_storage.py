import unittest,tempfile,json,csv,sys
from pathlib import Path
from unittest.mock import patch
from path_ladrc.storage import Log
from path_ladrc.session import Trial
from path_ladrc.core import Route,H
from path_ladrc.replay import main
import yaml


class StorageTests(unittest.TestCase):
    def test_roundtrip(self):
        for mode in ['manual','shadow']:
            with tempfile.TemporaryDirectory() as d:
                c=yaml.safe_load(Path('config/trial.yaml').read_text())
                c.update(root=d,site='desk',mode=mode,trial=1,vmax=.2,wmax=.3)
                r=Route('straight',.2,.3)
                log=Log(c,r.T)
                trial=Trial(r,c)
                for i in range(50):
                    row=trial.step(i*H,(0,0,0),(0,0),(0,0,0))
                    log.put('samples',row)
                log.close('operator_abort')
                self.assertFalse(json.loads((log.dir/'status.json').read_text())['complete'])
                with (log.dir/'samples.csv').open() as f:
                    rows=list(csv.DictReader(f))
                self.assertEqual(len(rows),50)
                if mode=='manual':
                    self.assertNotIn('limitedR',rows[0])
                else:
                    self.assertEqual(rows[0]['appliedR'],'nan')
                    with patch.object(sys,'argv',['replay',str(log.dir)]):
                        main()
