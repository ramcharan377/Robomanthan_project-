from setuptools import setup
from glob import glob
setup(name='edubot_autonomy', version='0.1.0', packages=['edubot_autonomy'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/edubot_autonomy']),
                  ('share/edubot_autonomy', ['package.xml']),
                  ('share/edubot_autonomy/behavior_trees', glob('behavior_trees/*.xml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='EduBot workspace maintainer', maintainer_email='maintainer@example.com',
      description='Automatic Nav2 missions for EduBot', license='Apache-2.0',
      entry_points={'console_scripts': ['mission_manager = edubot_autonomy.mission_manager:main']})
