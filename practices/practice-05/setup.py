from glob import glob
from setuptools import find_packages, setup


PACKAGE = 'practice05_slam'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        *[
            (f'share/{PACKAGE}/{directory}', sorted(glob(f'{directory}/{pattern}')))
            for directory, pattern in (
                ('config', '*.yaml'), ('launch', '*.launch.py'), ('maps', '*.*'),
                ('protos', '*.proto'), ('rviz', '*.rviz'), ('urdf', '*.urdf'), ('worlds', '*.wbt'),
            )
        ],
    ],
    install_requires=['setuptools'],
    maintainer='markpspsn',
    maintainer_email='mark.ps.psn@gmail.com',
    description='TurtleBot3 SLAM experiments for practice 5, variant 10',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'drive = practice05_slam.drive:main',
        'scan_order = practice05_slam.scan_order:main',
    ]},
)
