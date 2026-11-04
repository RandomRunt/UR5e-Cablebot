from glob import glob
from setuptools import setup

setup(
    name='cablebot_bringup', version='0.0.0', packages=['cablebot_bringup'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/cablebot_bringup']),
                ('share/cablebot_bringup', ['package.xml']),
                ('share/cablebot_bringup/launch', glob('launch/*.launch.py')),
                ('share/cablebot_bringup/config', glob('config/*.yaml') + glob('config/*.md') + glob('config/*.rviz'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot launch, configuration, recording and mock integration.', license='MIT',
    entry_points={'console_scripts': ['mock_backend = cablebot_bringup.mock_backend:main',
                                        'simulation_scene = cablebot_bringup.simulation_scene:main',
                                        'pose_markers = cablebot_bringup.pose_markers:main',
                                        'sim_d435 = cablebot_bringup.sim_d435:main']},
)
