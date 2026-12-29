import unittest
from outdoor_route import VMAX,WMAX,V_STOP,Control,Route
from outdoor_live import Outdoor
from wheel_current_trial import Trial,MAX_SPEED


class Speed(unittest.TestCase):
    def test_profiles(self):
        r=Route('straight',VMAX,WMAX,10)
        self.assertAlmostEqual(r.T,18.75)
        self.assertAlmostEqual(r.at(r.T/2).v_ref,1)
        s=Route('square',VMAX,WMAX,10)
        self.assertAlmostEqual(s.T,133.92)
        self.assertLessEqual(max(s.at(k*.005).v_ref for k in range(s.steps)),1.000001)

    def test_limits(self):
        self.assertEqual(Trial.max_speed,MAX_SPEED)
        self.assertGreater(Outdoor.max_speed*0.064,VMAX+0.354/2*WMAX)
        self.assertGreater(V_STOP,VMAX)
        c=Control(Route('straight',VMAX,WMAX,10))
        c.step(0,(0,0,0),(0,0))
        with self.assertRaisesRegex(RuntimeError,'unexpected velocity'):
            c.step(.005,(0,0,0),(20,20))
