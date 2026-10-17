from glob import glob
from setuptools import setup

setup(
    name='verification_pkg', version='0.0.0', packages=['verification_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/verification_pkg']),
                ('share/verification_pkg', ['package.xml']),
                ('share/verification_pkg/launch', glob('launch/*.launch.py')),
                ('share/verification_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['connection_verifier = verification_pkg.connection_verifier:main']},
)
