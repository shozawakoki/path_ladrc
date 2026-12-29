"""Generate a separate UTC-aware copy of the robot's locally modified UM982 logger."""
import argparse
import inspect
from pathlib import Path
from textwrap import indent


def _make_gps_raw(pos, gga, previous):
    import math
    import re
    if gga is None or pos.timestamp != gga.timestamp or pos.heading is None:
        return None
    fields = gga.raw.strip().split(',')
    if len(fields) < 10 or not fields[0].endswith('GGA'):
        return None
    utc = fields[1]
    if not re.fullmatch(r'(?:[01][0-9]|2[0-3])[0-5][0-9][0-5][0-9](?:\.[0-9]+)?', utc):
        return None
    if gga.timestamp == previous or gga.quality is None:
        return None
    if not all(x is not None and math.isfinite(x) for x in
               (gga.timestamp, gga.lat, gga.lon, gga.num_sats, gga.hdop, gga.alt, pos.heading)):
        return None
    # Coordinates, UTC, fix and height all come from one receiver sentence.
    return (f"HDT:$GNHDT,{pos.heading:.3f},T,GGA:$GNGGA,{utc},"
            f"{','.join(fields[2:6])},{gga.quality},{gga.num_sats},"
            f"{gga.hdop:.2f},{gga.alt:.3f},M")


def generate(src):
    start='                    lat_nmea, lat_dir = decimal_to_nmea_lat(pos.lat)'
    end='                    node.gps_raw_pub.publish(msg)'
    for token in ('def main():',start,end,'f"000000.00,"'):
        if src.count(token)!=1:
            raise ValueError('Unexpected local logger. Check '+token)
    i=src.index(start)
    if 'gga = client.get_gga()' not in src[src.index('def main():'):i]:
        raise ValueError('Missing GGA read')
    j=src.index(end,i)+len(end)
    if 'f"000000.00,"' not in src[i:j] or 'GGA:$GNGGA,' not in src[i:j]:
        raise ValueError('Unexpected GGA block')
    body="""payload = _make_gps_raw(pos, gga, last_published_fix)
if payload is not None:
    msg = String()
    msg.data = payload
    node.gps_raw_pub.publish(msg)
    last_published_fix = gga.timestamp"""
    out=src[:i]+indent(body,' '*20)+src[j:]
    out=out.replace('def main():',inspect.getsource(_make_gps_raw)+'\n\ndef main():')
    out=out.replace('def main():','def main():\n    last_published_fix = None')
    compile(out,'log_position_utc.py','exec')
    return out


def prepare(root):
    folder=root/'examples'
    target=folder/'log_position_utc.py'
    out=generate((folder/'log_position.py').read_text(encoding='utf8'))
    if target.exists() and target.read_text(encoding='utf8')==out:
        return target
    with target.open('x',encoding='utf8') as f:
        f.write(out)
    return target


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    print('Ready:',prepare(p.parse_args().root))
