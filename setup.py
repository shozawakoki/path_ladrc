from setuptools import setup
setup(name='path_ladrc',version='0.3.1',packages=['path_ladrc'],
      data_files=[('share/ament_index/resource_index/packages',['resource/path_ladrc']),
                  ('share/path_ladrc',['package.xml']),
                  ('share/path_ladrc/launch',['launch/trial.launch.py','launch/orange_sensors.launch.py']),
                  ('share/path_ladrc/config',['config/trial.yaml','config/orange2026b.yaml'])],
      entry_points={'console_scripts':['orange_probe=path_ladrc.probe:main','trial=path_ladrc.node:main','replay=path_ladrc.replay:main']})
