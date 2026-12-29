"""Build a private copy of the reviewed driver, without device calls."""
import argparse
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET
from inspect_current import HW,BR,REVS,BASE,digest

ROOT=Path(__file__).resolve().parent/'integration'
HEADERS={'mimo_control.hpp':'8482bcc89b858d450c885c925036adf78526dba4882bf5a868b2573616286f44',
         'wheel_continuous.hpp':'ff2f4fce149a10e81057ba12fff0f626615786b7756d4fa96ef9e573b14907d3'}


def stage(hw,br,pkg):
    files=dict(BASE[HW])
    files.update({'include/'+HW+'/'+n:v for n,v in HEADERS.items()})
    model='urdf/orange_go_2025.urdf'
    if digest(br/model)!=BASE[BR][model] or any(digest(hw/p)!=sha for p,sha in files.items()):
        raise ValueError('unreviewed source or URDF')
    pkg.mkdir(parents=True,exist_ok=False)
    for p,sha in files.items():
        (pkg/p).parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(hw/p,pkg/p)
        if digest(pkg/p)!=sha:
            raise ValueError('source changed')
    patch=ROOT/'zlac/disabled.patch'
    subprocess.run(['git','apply','--check',patch],cwd=pkg,check=True)
    subprocess.run(['git','apply',patch],cwd=pkg,check=True)
    for p in ['current_gate.hpp','path_current_port.hpp','bench/bench.hpp','bench/bench.yaml',
              'bench/controller.xml','zlac/current_shadow.hpp','zlac/driver.launch.py']:
        shutil.copyfile(ROOT/p,pkg/Path(p).name)
    shutil.copyfile(ROOT/'bench/package.xml.in',pkg/'package.xml')
    source=(ROOT/'bench/plugins.cpp').read_text()
    # Reuse the already tested controller, never register ReplaySystem here.
    source=source[:source.index('class ReplaySystem')]+source[source.index('class ReplayController'):]
    source=source.replace('PLUGINLIB_EXPORT_CLASS(axle_bench::ReplaySystem,hardware_interface::SystemInterface)','')
    (pkg/'plugins.cpp').write_text(source)
    cmake=(ROOT/'bench/CMakeLists.txt').read_text().replace('SHARED plugins.cpp)',
        'SHARED plugins.cpp src/zlac8015d_system.cpp)\ntarget_include_directories(axle_memory PRIVATE . include)')
    (pkg/'CMakeLists.txt').write_text(cmake.replace('bench.launch.py','driver.launch.py disabled.urdf'))
    plugin='axle_current_bench/ZlacDisabled'
    (pkg/'system.xml').write_text('<library path="axle_memory"><class name="'+plugin+
        '" type="zlac8015d_hardware::Zlac8015dSystemHardware" base_class_type="hardware_interface::SystemInterface"/></library>')
    robot=ET.parse(br/model)
    unit=robot.find('ros2_control')
    unit.set('name','ZlacCurrentDisabled')
    hardware=unit.find('hardware')
    params={p.get('name'):p.text for p in hardware.findall('param')}
    if params['node_id']!='1' or params['current_limit_a']!='8.0':
        raise ValueError('configuration changed')
    hardware.clear()
    ET.SubElement(hardware,'plugin').text=plugin
    for k,v in [('control_mode','path_current_shadow'),('node_id',params['node_id']),
                ('current_limit_a',params['current_limit_a'])]:
        ET.SubElement(hardware,'param',name=k).text=v
    for joint in unit.findall('joint'):
        for child in list(joint):
            joint.remove(child)
        for name in ('current_command_a','bench_sequence'):
            ET.SubElement(joint,'command_interface',name=name)
        for name in ('sim_applied_a','bench_ack'):
            ET.SubElement(joint,'state_interface',name=name)
    robot.write(pkg/'disabled.urdf',encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    src=Path.home()/'ros2_ws/src'
    for repo in (HW,BR):
        rev=subprocess.check_output(['git','-C',src/repo,'rev-parse','HEAD'],text=True).strip()
        if rev!=REVS[repo]:
            raise SystemExit('unexpected revision '+repo+' '+rev)
        print(repo,rev)
    stage(src/HW,src/BR,args.output.resolve())
