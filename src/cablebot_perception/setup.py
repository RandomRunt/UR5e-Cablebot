from glob import glob
from setuptools import setup

setup(
    name='cablebot_perception', version='0.0.0', packages=['cablebot_perception'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/cablebot_perception']),
                ('share/cablebot_perception', ['package.xml']),
                ('share/cablebot_perception/launch', glob('launch/*.launch.py')),
                # ('share/cablebot_perception/config', glob('config/*.yaml') + glob('config/*.md'))],
                ('share/cablebot_perception/config', glob('config/*.yaml') + glob('config/*.md')),
                ('lib/python3.10/site-packages/cablebot_perception/models', glob('cablebot_perception/models/*.pt'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Webcam workspace and D435 connector/port perception.', license='MIT',
    entry_points={'console_scripts': ['cable_pose_estimator = cablebot_perception.cable_pose_estimator:main',
                                        'port_locator = cablebot_perception.port_locator:main']},
)
