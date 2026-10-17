from glob import glob
from setuptools import setup

setup(
    name='static_frames_pkg', version='0.0.0', packages=['static_frames_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/static_frames_pkg']),
                ('share/static_frames_pkg', ['package.xml']),
                ('share/static_frames_pkg/launch', glob('launch/*.launch.py')),
                ('share/static_frames_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['static_frames = static_frames_pkg.static_frames:main']},
)
