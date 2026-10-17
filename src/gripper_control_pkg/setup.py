from glob import glob
from setuptools import setup

setup(
    name='gripper_control_pkg', version='0.0.0', packages=['gripper_control_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/gripper_control_pkg']),
                ('share/gripper_control_pkg', ['package.xml']),
                ('share/gripper_control_pkg/launch', glob('launch/*.launch.py')),
                ('share/gripper_control_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['gripper_controller = gripper_control_pkg.gripper_controller:main']},
)
