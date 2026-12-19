from glob import glob

from setuptools import find_packages, setup

package_name = 'tuw_marker'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config/rviz', glob('config/rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    extras_require={
        'test': [
            'pytest',
        ],
    },
    zip_safe=True,
    maintainer='Markus Bader',
    maintainer_email='markus.bader@tuwien.ac.at',
    description='Metapackage of tuw_marker with the demos on recorded bags of the real robot p1a',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'download_bag = tuw_marker.rosbag_download:main',
        ],
    },
)
