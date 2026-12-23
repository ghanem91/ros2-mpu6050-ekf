from glob import glob
from setuptools import setup

name = 'mpu6050_ekf'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy', 'pyserial'],
    maintainer='Ghaith Ghanem',
    maintainer_email='maintainer@example.invalid',
    description='Estimate MPU6050 tilt using a quaternion EKF and visualize it in RViz2.',
    license='All rights reserved',
    entry_points={'console_scripts': [
        'imu_station = mpu6050_ekf.imu_station:main',
        'imu_box_ekf = mpu6050_ekf.imu_box_ekf:main',
        'record_motion = mpu6050_ekf.record_motion:main',
    ]},
)
