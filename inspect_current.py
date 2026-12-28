"""Read-only comparison of the real workspace to the reviewed source baseline.
Does not launch nodes, load drivers, read devices or open CAN sockets.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import yaml

HW='zlac8015d_hardware'
BR='zlac8015d_can_bringup'
PKG='zlac_can_bringup'
REVS={HW:'e18b84dbbea71ed329c239723fe425bcea44fe1c',
      BR:'392bc2b71db01965e974aae47cb058ee720a2585'}
BASE={
 HW:{
 'src/zlac8015d_system.cpp':'b87cee19321c41eefd79142caad659b5b03deca1de79668e51a9cd695c3fae9d',
 'include/zlac8015d_hardware/zlac8015d_system.hpp':'ffbdceb55dc71da810915a9a941a2662af2193c34e64ed4aeb378e4f3454f4ac'},
 BR:{
 'urdf/orange_go_2025.urdf':'e72b4b5f10373949547e2673b867635168cf057a340434ff15eb3149f1eb4f52',
 'launch/zlac_can_bringup.launch.py':'de2d5e30957f1d1cb04d486b19965626881e7b97d279fab2ca525b1ee7500a1f',
 'config/controllers.yaml':'2fafe14574dbb2d0c10812b2ef4ddbb752bfab50344fc92267134e59a0e5aab3'}}
ENV=('ZLAC_CONTROL_MODE','ZLAC_WHEEL_NO_CURRENT_SLEW','ZLAC_WHEEL_ESO_USE_COMMAND')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


def configuration(share):
    control=ET.parse(share/'urdf/orange_go_2025.urdf').findall('ros2_control')
    if len(control)!=1:
        raise ValueError('expected one ros2_control system')
    unit=control[0]
    joints=unit.findall('joint')
    params={p.get('name'):p.text for p in unit.findall('hardware/param')}
    controllers=yaml.safe_load((share/'config/controllers.yaml').read_text())
    manager=controllers['controller_manager']['ros__parameters']
    return dict(plugin=unit.findtext('hardware/plugin'),
                joints=[dict(name=j.get('name'),
                             commands=[c.get('name') for c in j.findall('command_interface')])
                        for j in joints],
                update_rate=manager.get('update_rate'),
                controller_types=[v.get('type') for v in manager.values() if isinstance(v,dict)],
                urdf={k:params.get(k) for k in ('can_interface','node_id','control_mode',
                       'current_limit_a','no_breakaway_current_limit_a',
                       'current_rate_limit_a_per_s','feedback_timeout_ms')})


def audit(ws, isolated=False):
    ws=ws.expanduser().resolve()
    changes=[]
    result=dict(workspace=str(ws),drive_enabled_by_this_tool=False,
                shell_overrides={k:os.environ[k] for k in ENV if os.environ.get(k)},
                source={},installed={},differences=changes)
    if isolated:
        result['inspection_scope']='isolated child only'
        for key in ('AMENT_PREFIX_PATH','LD_LIBRARY_PATH','PYTHONPATH','CMAKE_PREFIX_PATH'):
            if any('path_dry_ws' in Path(item).resolve().parts
                   for item in os.environ.get(key,'').split(os.pathsep) if item):
                changes.append('unexpected dry workspace in '+key)
    if result['shell_overrides']:
        changes.append('ZLAC environment overrides in this shell')
    for name in (HW,BR):
        source=ws/'src'/name
        def git(*args):
            return subprocess.check_output(['git','-C',str(source),*args],text=True,
                                           stderr=subprocess.DEVNULL).strip()
        if Path(git('rev-parse','--show-toplevel')).resolve()!=source.resolve():
            raise ValueError('unexpected source root '+name)
        rev=git('rev-parse','HEAD')
        files={k:digest(source/k)==v for k,v in BASE[name].items()}
        dirty=git('diff','--name-only','HEAD','--').splitlines()
        result['source'][name]=dict(branch=git('branch','--show-current'),commit=rev,
                                     tracked_changes=dirty,reviewed_files=files)
        if rev!=REVS[name] or not all(files.values()) or dirty:
            changes.append('review source '+name)
        pkg=HW if name==HW else PKG
        prefix=ws/'install'/pkg
        if not (prefix/'share'/pkg).exists():
            prefix=ws/'install'
        selected=next((Path(p) for p in os.environ.get('AMENT_PREFIX_PATH','').split(os.pathsep)
                       if p and (Path(p)/'share/ament_index/resource_index/packages'/pkg).is_file()),None)
        entry=dict(prefix=str(prefix),shell_prefix=str(selected) if selected else None)
        if isolated and not selected:
            changes.append('package marker missing '+pkg)
        if selected and selected.resolve()!=prefix.resolve():
            changes.append('shell overlay differs '+pkg)
        result['installed'][pkg]=entry
        if name==HW:
            lib=prefix/'lib/libzlac8015d_hardware.so'
            entry['so_sha256']=digest(lib)
            if isolated:
                candidates=[Path(p)/lib.name for p in os.environ.get('LD_LIBRARY_PATH','').split(os.pathsep)
                            if p and (Path(p)/lib.name).is_file()]
                entry['ld_path_candidates']=[str(p) for p in candidates]
                if not candidates or candidates[0].resolve()!=lib.resolve():
                    changes.append('check LD_LIBRARY_PATH hardware library')

            entry['source_newer_than_so']=None
            if not entry['so_sha256']:
                changes.append('hardware library missing')
            elif all(files.values()):
                entry['source_newer_than_so']=any((source/k).stat().st_mtime_ns >
                                                  lib.stat().st_mtime_ns for k in files)
                if entry['source_newer_than_so']:
                    changes.append('check hardware build timestamps')
        else:
            share=prefix/'share'/pkg
            entry['reviewed_files']={k:digest(share/k)==v for k,v in BASE[BR].items()}
            if not all(entry['reviewed_files'].values()):
                changes.append('review installed bringup')
            entry.update(configuration(share))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--workspace',type=Path,default=Path.home()/'ros2_ws')
    p.add_argument('--isolated',action='store_true',help='require real package markers and library priority')
    args=p.parse_args()
    try:
        output=audit(args.workspace,args.isolated)
        print(json.dumps(output,indent=2,ensure_ascii=False))
    except (OSError,ValueError,KeyError,TypeError,AttributeError,subprocess.SubprocessError,
            ET.ParseError,yaml.YAMLError) as e:
        raise SystemExit(f'CHECK: {e}') from e
    if output['differences']:
        raise SystemExit(2)
