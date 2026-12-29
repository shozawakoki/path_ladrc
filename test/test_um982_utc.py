from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from prepare_um982_utc import _make_gps_raw,prepare
from outdoor_check import Local

SRC='''def main():
    while True:
        if True:
            if True:
                if True:
                    gga = client.get_gga()
                    lat_nmea, lat_dir = decimal_to_nmea_lat(pos.lat)
                    msg.data = (f"GGA:$GNGGA," f"000000.00,")
                    node.gps_raw_pub.publish(msg)
                    gga = client.get_gga()
                    break
'''


class Receiver(unittest.TestCase):
    def test_copy(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root/'examples').mkdir()
            src=root/'examples/log_position.py'
            src.write_text(SRC)
            target=prepare(root)
            self.assertEqual(prepare(root),target)
            self.assertEqual(src.read_text(),SRC)
            self.assertNotIn('000000.00',target.read_text())
            target.write_text('custom')
            with self.assertRaises(FileExistsError):
                prepare(root)

    def test_utc(self):
        pos=NS(timestamp=12.,heading=42.)
        gga=NS(raw='$GNGGA,123456.700,3500.1000,N,13900.2000,E,4,26,0.7,3,M',
               quality=4,num_sats=26,hdop=.7,alt=3.,lat=35.,lon=139.,timestamp=12.)
        msg=_make_gps_raw(pos,gga,None)
        self.assertEqual(Local().decode(msg)['utc'],'123456.700')
        self.assertEqual(Local().decode(msg)['fix'],4)
        self.assertIsNone(_make_gps_raw(pos,gga,12.))
        pos.timestamp=13.
        self.assertIsNone(_make_gps_raw(pos,gga,None))
        gga.timestamp=13.
        gga.raw=gga.raw.replace('123456.700','')
        self.assertIsNone(_make_gps_raw(pos,gga,None))
