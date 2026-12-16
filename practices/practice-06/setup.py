from glob import glob

from setuptools import setup


PACKAGE = 'practice06_nav2'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=[PACKAGE],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE]),
        ('share/' + PACKAGE, ['package.xml']),
        *[
            ('share/' + PACKAGE + '/' + folder, glob(folder + '/*'))
            for folder in (
                'behavior_trees', 'config', 'launch', 'maps', 'protos', 'rviz',
                'urdf', 'worlds',
            )
        ],
    ],
    install_requires=['setuptools'],
    maintainer='Арсений Мухаметов',
    maintainer_email='markpspsn@users.noreply.github.com',
    description='Nav2 experiments on the digit-10 course in Webots',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'scan_order = practice06_nav2.scan_order:main',
        'run_experiments = practice06_nav2.experiment:main',
        'plot_results = practice06_nav2.plot_results:main',
    ]},
)
