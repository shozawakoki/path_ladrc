import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import inspect_current as inspect


class InspectCurrent(unittest.TestCase):
    def test_source_install_and_overlay(self):
        with tempfile.TemporaryDirectory() as tmp:
            ws=Path(tmp)
            base={}
            for repo,pkg in ((inspect.HW,inspect.HW),(inspect.BR,inspect.PKG)):
                source=ws/'src'/repo
                prefix=ws/'install'/pkg
                files=({'src/mock.cpp':'dummy'} if repo==inspect.HW else {
                    'config/controllers.yaml':'controller_manager:\n  ros__parameters:\n    update_rate: 200\n',
                    'urdf/orange_go_2025.urdf':'<robot><ros2_control><hardware><plugin>test</plugin></hardware>'
                    '<joint name="L"><command_interface name="velocity"/></joint></ros2_control></robot>'})
                for name,text in files.items():
                    for parent in (source,prefix/'share'/pkg):
                        path=parent/name
                        path.parent.mkdir(parents=True,exist_ok=True)
                        path.write_text(text)
                base[repo]={name:inspect.digest(source/name) for name in files}
            lib=ws/'install'/inspect.HW/'lib/libzlac8015d_hardware.so'
            lib.parent.mkdir(parents=True)
            lib.write_bytes(b'not a loadable library')
            def fake_git(command,**kwargs):
                root=Path(command[2])
                return {'--show-toplevel':str(root),'HEAD':inspect.REVS[root.name],
                        '--show-current':'test','--':''}[command[-1]]
            with patch.dict(inspect.BASE,base), patch.dict(os.environ,{},clear=True), \
                    patch('inspect_current.subprocess.check_output',side_effect=fake_git):
                result=inspect.audit(ws)
                self.assertEqual(result['differences'],[])
                self.assertEqual(result['installed'][inspect.PKG]['joints'][0]['commands'],['velocity'])
                other=ws/'other'
                marker=other/'share/ament_index/resource_index/packages'/inspect.HW
                marker.parent.mkdir(parents=True)
                marker.touch()
                os.environ['AMENT_PREFIX_PATH']=str(other)
                os.environ['ZLAC_CONTROL_MODE']='test'
                (ws/'install'/inspect.PKG/'share'/inspect.PKG/'config/controllers.yaml').write_text(
                    'controller_manager:\n  ros__parameters:\n    update_rate: 100\n')
                changes=inspect.audit(ws)['differences']
                self.assertIn('review installed bringup',changes)
                self.assertIn('shell overlay differs '+inspect.HW,changes)
                self.assertIn('ZLAC environment overrides in this shell',changes)
