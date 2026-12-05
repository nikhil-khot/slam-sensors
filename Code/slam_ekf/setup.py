from glob import glob

from setuptools import setup

package_name = 'slam_ekf'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Planar EKF fusing wheel odometry and IMU (Stage 3.2, Config D)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['ekf_node = slam_ekf.ekf_node:main']},
)
