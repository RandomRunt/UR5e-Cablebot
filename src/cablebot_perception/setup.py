from glob import glob
from setuptools import setup

setup(
    name='cablebot_perception', version='0.0.0', packages=['cablebot_perception'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/cablebot_perception']),
                ('share/cablebot_perception', ['package.xml']),
                ('share/cablebot_perception/launch', glob('launch/*.launch.py')),
                ('share/cablebot_perception/config', glob('config/*.yaml') + glob('config/*.md')),
                ('share/cablebot_perception/models', glob('models/*.pt') + glob('models/*.md')),
                ('share/cablebot_perception', ['requirements-yolo.txt'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='D435 scene perception: port box, ports and cables.', license='MIT',
    entry_points={'console_scripts': ['cable_pose_estimator = cablebot_perception.cable_pose_estimator:main']},
)
