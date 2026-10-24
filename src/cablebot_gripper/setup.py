from glob import glob
from setuptools import setup

setup(
    name='cablebot_gripper', version='0.0.0', packages=['cablebot_gripper'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/cablebot_gripper']),
                ('share/cablebot_gripper', ['package.xml']),
                ('share/cablebot_gripper/launch', glob('launch/*.launch.py')),
                ('share/cablebot_gripper/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Disabled, mock and Teensy serial gripper control.', license='MIT',
    entry_points={'console_scripts': ['gripper_controller = cablebot_gripper.gripper_controller:main']},
)
