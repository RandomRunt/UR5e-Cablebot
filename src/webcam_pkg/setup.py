from glob import glob
from setuptools import setup

setup(
    name='webcam_pkg', version='0.0.0', packages=['webcam_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/webcam_pkg']),
                ('share/webcam_pkg', ['package.xml']),
                ('share/webcam_pkg/launch', glob('launch/*.launch.py')),
                ('share/webcam_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['webcam = webcam_pkg.webcam:main']},
)
