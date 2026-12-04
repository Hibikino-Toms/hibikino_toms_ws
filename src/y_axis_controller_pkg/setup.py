from setuptools import setup

setup(
    name='y_axis_controller_pkg', version='0.1.0', packages=['y_axis_controller_pkg'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/y_axis_controller_pkg']),
        ('share/y_axis_controller_pkg', ['package.xml', 'README_ja.md']),
        ('share/y_axis_controller_pkg/config', ['config/y_axis.yaml']),
        ('share/y_axis_controller_pkg/launch', ['launch/y_axis.launch.py']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Hibikino-Toms', maintainer_email='hibikinotoms2022@gmail.com',
    description='Realtime Y stage control and standalone commissioning.', license='Apache-2.0',
    entry_points={'console_scripts': [
        'y_axis_controller = y_axis_controller_pkg.node:main',
        'y_axis_check = y_axis_controller_pkg.node:check_main',
        'y_axis_startup_reset = y_axis_controller_pkg.startup_reset:main',
    ]},
)
