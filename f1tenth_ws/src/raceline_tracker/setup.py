from glob import glob

from setuptools import find_packages, setup

package_name = 'raceline_tracker'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sid2404',
    maintainer_email='smn6@illinois.edu',
    description='ECE484 team Rogue: raceline tracker (curvature feedforward + Stanley-style feedback)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'raceline_tracker = raceline_tracker.tracker_node:main',
        ],
    },
)
