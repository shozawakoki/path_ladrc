"""Read-only local checkout inspection. No importing receiver code or reading logs."""
import argparse
import ast
import subprocess
from pathlib import Path


def evidence(source):
    tree=ast.parse(source)
    has_publisher=False
    raw=False
    for node in ast.walk(tree):
        if isinstance(node,ast.Call):
            fn=node.func
            if getattr(fn,'attr',getattr(fn,'id',None))=='create_publisher':
                has_publisher=True
        if isinstance(node,ast.Constant) and isinstance(node.value,str):
            if node.value.strip('/')=='gps_raw':
                raw=True
    return has_publisher,raw


def inspect(root):
    if not (root/'examples/log_position.py').is_file():
        raise SystemExit('Expected a checkout containing examples/log_position.py')
    def git(*args):
        try:
            return subprocess.check_output(['git','-C',str(root),*args],
                                           text=True,stderr=subprocess.DEVNULL).strip()
        except (OSError,subprocess.CalledProcessError):
            return None
    print('branch:',git('branch','--show-current') or 'unknown/detached')
    print('commit:',git('rev-parse','HEAD') or 'unknown')
    files=[root/'examples/log_position.py',root/'um982/client.py']
    for sub in ('examples','um982','um982_ros'):
        base=root/sub
        if base.is_dir():
            files.extend(sorted(base.rglob('*.py')))
    for path in dict.fromkeys(files):
        if not path.is_file() or not path.resolve().is_relative_to(root):
            continue
        local=str(path.relative_to(root))
        try:
            pub,raw=evidence(path.read_text(encoding='utf-8-sig'))
        except (SyntaxError,UnicodeError,OSError):
            print(local,'unreadable')
            continue
        if pub or raw or path in files[:2]:
            status=git('status','--porcelain','--',local)
            state='unknown' if status is None else ('changed' if status else 'clean')
            print(local,state,'create_publisher=',pub,'gps_raw_literal=',raw)
    print('Static hints only. Check actual publishers with ros2 topic info -v /gps_raw.')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('checkout',type=Path)
    inspect(p.parse_args().checkout.expanduser().resolve())
