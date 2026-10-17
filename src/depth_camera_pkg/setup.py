from glob import glob
from setuptools import setup

setup(
    name='depth_camera_pkg', version='0.0.0', packages=['depth_camera_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/depth_camera_pkg']),
                ('share/depth_camera_pkg', ['package.xml']),
                ('share/depth_camera_pkg/launch', glob('launch/*.launch.py')),
                ('share/depth_camera_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['depth_camera = depth_camera_pkg.depth_camera:main']},
)
