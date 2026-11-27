from setuptools import setup, find_packages

setup(
    name="ee_grab_pkg",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/ee_grab_pkg"]),
        ("share/ee_grab_pkg", ["package.xml"]),
        ("share/ee_grab_pkg/config", ["config/grab.yaml"]),
    ],
    install_requires=["setuptools"],
    entry_points={
        "console_scripts": [
            "ee_grab = ee_grab_pkg.node:main",
        ]
    },
)
