from setuptools import setup
setup(name='path_ladrc',version='0.2.0',packages=['path_ladrc'],
      data_files=[('share/ament_index/resource_index/packages',['resource/path_ladrc']),
                  ('share/path_ladrc',['package.xml']),
                  ('share/path_ladrc/launch',['launch/trial.launch.py']),
                  ('share/path_ladrc/config',['config/trial.yaml'])],
      entry_points={'console_scripts':['trial=path_ladrc.node:main','replay=path_ladrc.replay:main']})
