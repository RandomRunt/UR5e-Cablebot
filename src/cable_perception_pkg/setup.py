from glob import glob
from setuptools import setup

setup(
    name='cable_perception_pkg', version='0.0.0', packages=['cable_perception_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/cable_perception_pkg']),
                ('share/cable_perception_pkg', ['package.xml']),
                ('share/cable_perception_pkg/launch', glob('launch/*.launch.py')),
                ('share/cable_perception_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['cable_pose_estimator = cable_perception_pkg.cable_pose_estimator:main']},
)
