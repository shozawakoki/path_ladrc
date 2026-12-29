"""Rebuild a completed outdoor survey summary without ROS or hardware."""
import argparse
import json
from pathlib import Path
from outdoor_check import FULL, TOPICS, summary


def rebuild(folder):
    status=json.loads((folder/'status.json').read_text())
    if status.get('complete') is not True or status.get('log_error'):
        raise ValueError('recording incomplete or log error')
    cfg=json.loads((folder/'meta.json').read_text())['cfg']
    if cfg['site']!='outdoor' or cfg['topics'] not in (FULL,TOPICS):
        raise ValueError('unrecognized outdoor topic set')
    diagnostic=cfg.get('diagnostic_only',False) or cfg['condition']=='static_diagnostic'
    result=summary(folder,cfg['mode'],cfg['seconds'],cfg.get('distance'),cfg['topics'],diagnostic)
    data=json.dumps(result,indent=2,allow_nan=False)
    with (folder/'summary.json').open('x') as out:
        out.write(data+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    folder=parser.parse_args().folder
    print(json.dumps(rebuild(folder),indent=2))
    print('Saved',folder/'summary.json')
