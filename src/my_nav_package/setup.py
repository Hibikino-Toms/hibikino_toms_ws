from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'my_nav_package'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README_imu_fusion_ja.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')), # マップがある場合
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ylab',
    maintainer_email='hibikinotoms2022@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'navigation_patrol = my_nav_package.navigation_patrol:main',
            'livox_imu_bias_corrector = my_nav_package.livox_imu_bias_corrector:main',
            'waypoint_survey = my_nav_package.waypoint_survey:main',
            'patrol_obstacle_guard = my_nav_package.patrol_obstacle_guard:main',
        ],
    },
)
