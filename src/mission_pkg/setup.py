from glob import glob
from setuptools import setup

setup(
    name='mission_pkg', version='0.0.0', packages=['mission_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/mission_pkg']),
                ('share/mission_pkg', ['package.xml']),
                ('share/mission_pkg/launch', glob('launch/*.launch.py')),
                ('share/mission_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['mission_controller = mission_pkg.mission_controller:main']},
)
