from glob import glob
from setuptools import setup

setup(
    name='ui_pkg', version='0.0.0', packages=['ui_pkg'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/ui_pkg']),
                ('share/ui_pkg', ['package.xml']),
                ('share/ui_pkg/launch', glob('launch/*.launch.py')),
                ('share/ui_pkg/config', glob('config/*.yaml') + glob('config/*.md'))],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Cablebot team', maintainer_email='cablebot@example.com',
    description='Cablebot architecture scaffold', license='MIT',
    entry_points={'console_scripts': ['task_ui = ui_pkg.task_ui:main']},
)
