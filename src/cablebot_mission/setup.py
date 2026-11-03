from glob import glob
from setuptools import setup

setup(
    name='cablebot_mission', version='0.0.0', packages=['cablebot_mission'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/cablebot_mission']),
                ('share/cablebot_mission', ['package.xml']),
                ('share/cablebot_mission/launch', glob('launch/*.launch.py')),
                ('share/cablebot_mission/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cable pickup and fixture transfer mission sequencing.', license='MIT',
    entry_points={'console_scripts': ['mission_controller = cablebot_mission.mission_controller:main',
                                        'representative_path = cablebot_mission.representative_path:main']},
)
