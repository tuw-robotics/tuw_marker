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
        # copies of the config files of the marker_* packages used by the demos
        ('share/' + package_name + '/config/marker_server',
         glob('config/marker_server/*.yml')),
        ('share/' + package_name + '/config/marker_aruco_opencv',
         glob('config/marker_aruco_opencv/*.yml')),
        ('share/' + package_name + '/config/marker_ekf2d', glob('config/marker_ekf2d/*.yml')),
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
