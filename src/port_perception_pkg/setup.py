from glob import glob
from setuptools import setup

setup(
    name='port_perception_pkg', version='0.0.0', packages=['port_perception_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/port_perception_pkg']),
                ('share/port_perception_pkg', ['package.xml']),
                ('share/port_perception_pkg/launch', glob('launch/*.launch.py')),
                ('share/port_perception_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['port_locator = port_perception_pkg.port_locator:main']},
)
